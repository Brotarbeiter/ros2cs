// Copyright 2019-2021 Robotec.ai
// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Modifications by Jianbin Liu:
// - Added coordinated shutdown of nodes, wait set, and rcl context.
// - Added spin callback tracking to prevent synchronous call reentry.
// - Serialized wait set access and reduced reconnect/spin noise.
// - Suppressed the static shutdown finalizer after explicit Shutdown.
// - Clarified context and wait-set lifecycle invariants.
// - Pruned directly disposed nodes before enforcing name uniqueness.
// - Added opt-in node options without changing the default CreateNode overload.
// - Added TryShutdown/TryRemoveNode release outcomes; a retryable shutdown failure keeps the context
//   owned so the next Shutdown resumes it, and Init is rejected until then.
// - Kept uncertain rcl_shutdown errors in the shutdown result and ignored same-thread reentry.
// - Rolled back the context through the shutdown state machine when wait-set initialization fails.
// - Published the RMW identifier to the Windows typesupport backend preload on Init.
// - Kept every Init step after rclcs_init under the rollback.
// - Logged node creation results only after registration and outside the global lock.
// - Rejected NaN and infinite spin timeout values in ValidateSpinTimeout.
// - Split lifecycle, node management, and spin paths into partial files under runtime/.

using System;
using System.Collections.Generic;
using System.Threading;

namespace ROS2
{
  /// <summary> Primary ros2 C# static class </summary>
  /// <remarks> This class interfaces with rcl library to handle initalization, shutdown,
  /// creation and removal of nodes as well as spinning (no executors are implemented).
  /// Note that the interface is through rcl and not rclcpp, the primary reason is that marshalling
  /// into generic interface api is not feasible, especially when we don't know all possible instantiations
  /// (as it is the case with custom generated messages).
  /// </remarks>
  public static partial class Ros2cs
  {
    private static readonly Destructor destructor = new Destructor();
    private static readonly object mutex = new object();
    // Guards native context validation/finalization without participating in node lock ordering.
    private static readonly object contextMutex = new object();
    // Wait set access is serialized separately; Shutdown triggers WakeSpin() to interrupt active waits promptly.
    private static readonly object waitSetMutex = new object();
    private const int FinalizerWaitSetMutexTimeoutMs = 100;
    [ThreadStatic]
    // Tracks callback execution per spinning thread to reject deadlock-prone synchronous client calls.
    private static int spinCallbackDepth;
    [ThreadStatic]
    private static int spinInvocationDepth;
    [ThreadStatic]
    private static ISubscriptionBase[] spinSubscriptionSnapshot;
    [ThreadStatic]
    private static IClientBase[] spinClientSnapshot;
    [ThreadStatic]
    private static IServiceBase[] spinServiceSnapshot;
    private static volatile bool initialized = false;  // for most part equivalent to rcl::ok()
    // true before first Init() so shutdown never finalizes a context in the pre-init state.
    // After Init(), it prevents rcl_context_fini from running twice across shutdown attempts.
    private static volatile bool contextFinalized = true;
    // Guarded by mutex. A shutdown that could not release the context keeps it owned so a later
    // Shutdown resumes at the failed step and Init cannot overwrite a context that is still live.
    private static bool shutdownPending;
    // Guarded by mutex. True while a shutdown attempt runs; lock is reentrant, so a call from a callback
    // on the same thread (for example a logger callback) must not run or complete the outer attempt.
    private static bool shutdownRunning;
    private static bool rclShutdownCompleted;
    // Terminal errors collected across the attempts of one shutdown, and the outcome of the last one.
    private static List<Exception> shutdownTerminalErrors;
    private static NativeReleaseResult lastShutdownResult = NativeReleaseResult.AlreadyReleased;
    private static AggregateException lastShutdownError;
    private static rcl_context_t global_context;  // a simplification, we only use global default context
    private static rcl_allocator_t default_allocator;
    private static List<INode> nodes = new List<INode>(); // kept to shutdown everything in order
    private static readonly Lazy<string> RmwImplementation =
      new Lazy<string>(() => Utils.PtrToString(NativeRmwInterface.rmw_native_interface_get_implementation_identifier()));
    private const string DirectSpinFallbackEnvVar = "ROS2CS_SPIN_FALLBACK";
    private static WaitSet WaitSet;
    private static readonly AutoResetEvent directSpinWakeEvent = new AutoResetEvent(false);
    private static readonly object emptySpinWakeLock = new object();
    private static long emptySpinWakeGeneration;
    private static readonly List<GuardCondition> guardConditions = new List<GuardCondition>();
    private static volatile GuardCondition spinWakeupGuardCondition;
    private static bool destructorFinalizerSuppressed;
    private static volatile bool useDirectSpinFallback;
    private static volatile string directSpinFallbackReason;
    private static int directSpinFallbackLogged;
    private static volatile bool waitSetWaitActive;
    private static volatile bool directSpinWaitActive;

    /// <summary>Expose the process wait set to friend tests without widening the public API.</summary>
    internal static WaitSet GetWaitSetForTests()
    {
      return WaitSet;
    }

    /// <summary>Expose the wait-set gate to deterministic lifecycle tests.</summary>
    internal static object GetWaitSetMutexForTests()
    {
      return waitSetMutex;
    }

    /// <summary>Report whether a wait-set native wait is currently in progress.</summary>
    internal static bool IsWaitSetWaitActiveForTests
    {
      get { return waitSetWaitActive; }
    }

    internal static bool IsSpinActiveForTests
    {
      get { return waitSetWaitActive || directSpinWaitActive; }
    }

    internal static string ActiveSpinModeForTests
    {
      get { return useDirectSpinFallback ? "direct" : "wait-set"; }
    }

    /// <summary>Synchronize tests after the current spin snapshot has been captured.</summary>
    internal static Action SpinSnapshotReadyHookForTests { get; set; }

    /// <summary>Enter the wait-set gate for explicit disposal or bounded finalization.</summary>
    internal static bool TryEnterWaitSetMutex(bool explicitDisposal)
    {
      if (explicitDisposal)
      {
        Monitor.Enter(waitSetMutex);
        return true;
      }

      return Monitor.TryEnter(waitSetMutex, FinalizerWaitSetMutexTimeoutMs);
    }

    /// <summary>Leave the wait-set gate acquired by a disposal path.</summary>
    internal static void ExitWaitSetMutex()
    {
      Monitor.Exit(waitSetMutex);
    }

    /// <summary>Whether the current thread is executing subscription/client/service callbacks.</summary>
    internal static bool IsInSpinCallback
    {
      get { return spinCallbackDepth > 0; }
    }

    /// <summary>Return the active RMW implementation identifier reported by the native rmw layer.</summary>
    public static string GetRMWImplementation()
    {
      return RmwImplementation.Value;
    }

    /// <summary>Create an internal guard condition bound to the active Ros2cs context.</summary>
    /// <remarks>
    /// Kept internal because user callers cannot attach custom guard conditions to the process wait set;
    /// use <see cref="WakeSpin"/> to interrupt waiting spin threads.
    /// Call <see cref="GuardCondition.Dispose"/> to release it early; any remaining live guard
    /// conditions are disposed automatically by <see cref="Shutdown"/> before context finalization.
    /// </remarks>
    internal static GuardCondition CreateGuardCondition()
    {
      lock (mutex)
      {
        if (!initialized || contextFinalized)
        {
          throw new InvalidOperationException("Ros2cs must be initialized before creating a GuardCondition.");
        }
        var guardCondition = new GuardCondition(ref global_context, UnregisterGuardCondition);
        guardConditions.Add(guardCondition);
        return guardCondition;
      }
    }

    /// <summary>
    /// Wake any active <see cref="SpinOnce(INode,double)"/> or <see cref="Spin(INode,double)"/>
    /// wait immediately in both wait-set and direct-spin modes.
    /// </summary>
    /// <remarks>
    /// Safe to call from any thread, including concurrently with shutdown.
    /// If called while no <see cref="SpinOnce(INode,double)"/> is waiting, the wakeup signal is
    /// retained so the next wait-set or direct <see cref="SpinOnce(INode,double)"/> with registered
    /// entities returns immediately.
    /// </remarks>
    public static void WakeSpin()
    {
      GuardCondition wakeup = spinWakeupGuardCondition;
      if (wakeup != null && !wakeup.TryTrigger() && !wakeup.IsDisposed && initialized)
      {
        Ros2csLogger.GetInstance().LogWarning("WakeSpin failed to trigger wait-set wakeup guard condition.");
      }
      directSpinWakeEvent.Set();
      lock (emptySpinWakeLock)
      {
        emptySpinWakeGeneration++;
        Monitor.PulseAll(emptySpinWakeLock);
      }
    }

    private static long ReadEmptySpinWakeGeneration()
    {
      lock (emptySpinWakeLock)
      {
        return emptySpinWakeGeneration;
      }
    }

    private static void SleepForEmptySpin(long wakeGeneration, double timeoutSec)
    {
      if (!initialized || timeoutSec <= 0)
      {
        return;
      }

      // Use a dedicated leaf lock + generation counter so idle Spin() threads wake immediately
      // on WakeSpin()/Shutdown() without stealing directSpinWakeEvent signals.
      lock (emptySpinWakeLock)
      {
        if (!initialized || emptySpinWakeGeneration != wakeGeneration)
        {
          return;
        }
        Monitor.Wait(emptySpinWakeLock, TimeSpan.FromSeconds(timeoutSec));
      }
    }

    private static void UnregisterGuardCondition(GuardCondition guardCondition)
    {
      lock (mutex)
      {
        guardConditions.Remove(guardCondition);
      }
    }

    /// <summary> Whether ros2 C# is initialized </summary>
    /// <remarks>
    /// Only when this function returns true a node can be created and spinning works
    /// </remarks>
    public static bool Ok()
    {
      return initialized && !contextFinalized;
    }

    /// <summary> Helper class to handle Ros2cs finalization </summary>
    /// <remarks> Could be understood as Ros2cs destructor. Can be called from GC if Shutdown
    /// was not called explicitly. Also, handles context finalization. </remarks>
    private sealed class Destructor
    {
      ~Destructor()
      {
        try
        {
          Ros2cs.Shutdown();
        }
        catch
        {
        }
      }
    }

    /// <summary>Prevent the static finalizer from re-entering Shutdown after explicit shutdown starts.</summary>
    private static void SuppressDestructorFinalizer()
    {
      if (destructorFinalizerSuppressed)
      {
        return;
      }

      GC.SuppressFinalize(destructor);
      destructorFinalizerSuppressed = true;
    }

    /// <summary>Lazy-create the exception collection used by coordinated shutdown.</summary>
    private static void AddException(ref List<Exception> exceptions, Exception exception)
    {
      if (exceptions == null)
      {
        exceptions = new List<Exception>();
      }
      exceptions.Add(exception);
    }
  }
}
