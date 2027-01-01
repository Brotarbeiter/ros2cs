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
// - Added TryShutdown release outcomes and init rollback state machine.
// - Split Ros2cs lifecycle implementation into runtime/Ros2cs.Lifecycle.cs.

using System;
using System.Collections.Generic;
using System.Runtime.ExceptionServices;

namespace ROS2
{
  public static partial class Ros2cs
  {
    /// <summary> Globally initialize ros2 (rcl) </summary>
    /// <remarks> Note that only a single context is used. If needed, support for multiple
    /// contexts can be added in a rather straightforward way throughout api.
    /// Throws InvalidOperationException while a previous shutdown reported
    /// <see cref="NativeReleaseResult.RetryableFailure"/>, because that context is still owned.
    /// Init is allowed after <see cref="NativeReleaseResult.TerminalFailure"/> because ros2cs no
    /// longer holds a native handle it could release. That is a recovery path, not a guarantee:
    /// lower layers may still hold resources from the failed shutdown. </remarks>
    public static void Init()
    {
      lock (mutex)
      {
        if (initialized)
        {
          return;
        }
        if (shutdownPending)
        {
          throw new InvalidOperationException(
            "Ros2cs cannot initialize while a previous shutdown still owns the native context; call Shutdown again first.");
        }

        Exception initError = null;
        lock (contextMutex)
        {
          default_allocator = NativeRcl.rcutils_get_default_allocator();
          global_context = NativeRcl.rcl_get_zero_initialized_context();
          Utils.CheckReturnEnum(NativeRclInterface.rclcs_init(ref global_context, default_allocator));
          // Every step after rclcs_init runs under the rollback, so a failure never leaves a live context unowned.
          try
          {
            WaitSet = new WaitSet(ref global_context, default_allocator);
            directSpinWakeEvent.Reset();
            spinWakeupGuardCondition = new GuardCondition(ref global_context, null);
            if (NativeLifecycleFaultInjection.Decide(NativeLifecycleCall.InitCompletion, null) != NativeLifecycleFault.None)
            {
              throw new InvalidOperationException("Injected failure after the wait set was created.");
            }
            useDirectSpinFallback = ResolveDirectSpinFallback(out directSpinFallbackReason);
            directSpinFallbackLogged = 0;
            TypeSupportBackends.RmwImplementation = GetRMWImplementation();
            initialized = true;
          }
          catch (Exception e)
          {
            initError = e;
          }
          // The context is live either way; a failed Init hands it to the shutdown state machine below.
          contextFinalized = false;
        }
        if (initError != null)
        {
          // Outside contextMutex: the shutdown path takes waitSetMutex, which ranks after Ros2cs.mutex
          // but must not be taken under the contextMutex leaf.
          RollBackFailedInit(initError);
        }
        lastShutdownResult = NativeReleaseResult.AlreadyReleased;
        lastShutdownError = null;
        if (destructorFinalizerSuppressed)
        {
          GC.ReRegisterForFinalize(destructor);
          destructorFinalizerSuppressed = false;
        }
      }
    }

    /// <summary>Release the context of an Init that failed after rclcs_init succeeded.</summary>
    /// <remarks>
    /// Uses the same steps as Shutdown, so a rollback that cannot release the context keeps it owned:
    /// Init stays rejected and the next Shutdown resumes the failed step. Rethrows the original Init
    /// error when the rollback is clean, otherwise throws it together with the rollback errors.
    /// </remarks>
    private static void RollBackFailedInit(Exception initError)
    {
      shutdownPending = true;
      rclShutdownCompleted = false;
      shutdownTerminalErrors = null;
      shutdownRunning = true;
      AggregateException rollbackError;
      try
      {
        ContinueShutdown(out rollbackError);
      }
      finally
      {
        shutdownRunning = false;
      }

      if (rollbackError == null)
      {
        ExceptionDispatchInfo.Capture(initError).Throw();
      }
      List<Exception> errors = new List<Exception> { initError };
      errors.AddRange(rollbackError.InnerExceptions);
      throw new AggregateException("Ros2cs initialization failed and its rollback reported errors.", errors);
    }

    /// <summary> Globally shutdown ros2 (rcl) </summary>
    /// <remarks> Disposes all nodes, the wait set and the rcl context. Ok() returns false once
    /// Shutdown starts. Throws an AggregateException only from a call that ran native cleanup and hit
    /// an error. After <see cref="NativeReleaseResult.RetryableFailure"/> the next call resumes the
    /// failed step; after a completed shutdown further calls do nothing.
    /// Use <see cref="TryShutdown"/> to read the native outcome. </remarks>
    public static void Shutdown()
    {
      ShutdownCore(out AggregateException error, out bool performed);
      if (performed && error != null)
      {
        throw error;
      }
    }

    /// <summary> Globally shutdown ros2 (rcl) and report the native outcome instead of throwing. </summary>
    /// <remarks>
    /// <list type="bullet">
    /// <item><see cref="NativeReleaseResult.Succeeded"/>: this call completed shutdown without error.</item>
    /// <item><see cref="NativeReleaseResult.AlreadyReleased"/>: not initialized, or the last shutdown
    /// succeeded. Nothing was done.</item>
    /// <item><see cref="NativeReleaseResult.RetryableFailure"/>: rcl_shutdown failed, or
    /// rcl_context_fini rejected the context before cleaning it up. The failed step may be called
    /// again: the context is still owned, Ok() is false and Init is rejected. It does not mean that
    /// nothing irreversible happened earlier in the shutdown. Call TryShutdown or Shutdown again to
    /// resume. A call made from a callback inside a running shutdown on the same thread (for example
    /// a logger callback) does nothing and also reports this result; the running call finishes.</item>
    /// <item><see cref="NativeReleaseResult.TerminalFailure"/>: node, wait set or context cleanup ran
    /// and reported an error, or rcl_shutdown reported an error other than INVALID_ARGUMENT, in this
    /// or an earlier attempt of the same shutdown. No native resource is released twice. The result
    /// is kept until the next successful Init.</item>
    /// </list>
    /// </remarks>
    /// <param name="error"> Errors behind a failure result, or null. </param>
    public static NativeReleaseResult TryShutdown(out Exception error)
    {
      NativeReleaseResult result = ShutdownCore(out AggregateException shutdownError, out _);
      error = shutdownError;
      return result;
    }

    /// <summary>Start or resume shutdown; performed is true when this call ran native cleanup.</summary>
    private static NativeReleaseResult ShutdownCore(out AggregateException error, out bool performed)
    {
      lock (mutex)
      {
        if (shutdownRunning)
        {
          // Only the thread that holds mutex can get here, from a callback inside the running attempt.
          performed = false;
          error = new AggregateException(
            new InvalidOperationException("Ros2cs shutdown is already running on this thread."));
          return NativeReleaseResult.RetryableFailure;
        }

        if (!initialized && !shutdownPending)
        {
          performed = false;
          error = lastShutdownError;
          return lastShutdownResult == NativeReleaseResult.TerminalFailure
            ? NativeReleaseResult.TerminalFailure
            : NativeReleaseResult.AlreadyReleased;
        }

        performed = true;
        shutdownRunning = true;
        try
        {
          if (initialized)
          {
            SuppressDestructorFinalizer();
            initialized = false;
            shutdownPending = true;
            rclShutdownCompleted = false;
            shutdownTerminalErrors = null;
            Ros2csLogger.GetInstance().LogInfo("Ros2cs shutdown");
          }

          // Interrupt any in-flight rcl_wait or direct-spin sleep before blocking on waitSetMutex.
          WakeSpin();
          return ContinueShutdown(out error);
        }
        finally
        {
          shutdownRunning = false;
        }
      }
    }

    /// <summary>Run the remaining shutdown steps in order. A retryable failure stops before later
    /// steps, because each step requires the previous one to have completed.</summary>
    private static NativeReleaseResult ContinueShutdown(out AggregateException error)
    {
      List<Exception> attemptErrors = null;

      // Wait for any in-flight rcl_wait before finalizing entity handles stored in the wait set.
      lock (waitSetMutex)
      {
        // Dispose nodes before rcl_shutdown so child handles can finalize against a valid context.
        // Explicit node release never reports a retryable failure, so every node leaves the list.
        foreach (INode node in nodes.ToArray())
        {
          NativeReleaseResult nodeResult =
            ((Node)node).ReleaseExplicitly(false, out AggregateException nodeError, out bool nodePerformed);
          nodes.Remove(node);
          if (nodePerformed && nodeResult == NativeReleaseResult.TerminalFailure)
          {
            AddTerminalShutdownError(ref attemptErrors, nodeError);
          }
        }

        if (WaitSet != null)
        {
          try
          {
            WaitSet.Dispose();
          }
          catch (Exception e)
          {
            // rcl_wait_set_fini releases the wait set even when it reports an error.
            AddTerminalShutdownError(ref attemptErrors, e);
          }
          finally
          {
            WaitSet = null;
          }
        }

        GuardCondition wakeup = spinWakeupGuardCondition;
        spinWakeupGuardCondition = null;
        if (wakeup != null)
        {
          try
          {
            wakeup.Dispose();
          }
          catch (Exception e)
          {
            AddTerminalShutdownError(ref attemptErrors, e);
          }
        }

        if (guardConditions.Count > 0)
        {
          GuardCondition[] remainingGuards = guardConditions.ToArray();
          guardConditions.Clear();
          foreach (GuardCondition guard in remainingGuards)
          {
            try
            {
              guard.Dispose();
            }
            catch (Exception e)
            {
              AddTerminalShutdownError(ref attemptErrors, e);
            }
          }
        }
      }

      useDirectSpinFallback = false;
      directSpinFallbackReason = null;
      directSpinFallbackLogged = 0;

      if (!rclShutdownCompleted)
      {
        int ret = NativeLifecycleFaultInjection.Invoke(
          NativeLifecycleCall.Shutdown, null, () => NativeRcl.rcl_shutdown(ref global_context));
        // ALREADY_SHUTDOWN means an earlier attempt completed this step. On failure rcl keeps the
        // context valid, so rcl_shutdown may be called again, but the rmw layer may already have
        // changed state: rmw_zenoh_cpp marks itself shut down before a step that can fail, and a later
        // call then returns OK. Only INVALID_ARGUMENT is a known check that runs before any state
        // change; any other error stays in the shutdown result so a retry cannot turn it into success.
        if (ret == (int)RCLReturnEnum.RCL_RET_OK || ret == (int)RCLReturnEnum.RCL_RET_ALREADY_SHUTDOWN)
        {
          rclShutdownCompleted = true;
        }
        else
        {
          Exception shutdownError = Utils.CreateRclException(ret, Utils.PopRclErrorString());
          if (ret == (int)RCLReturnEnum.RCL_RET_INVALID_ARGUMENT)
          {
            AddException(ref attemptErrors, shutdownError);
          }
          else
          {
            AddTerminalShutdownError(ref attemptErrors, shutdownError);
          }
          error = new AggregateException(attemptErrors);
          return NativeReleaseResult.RetryableFailure;
        }
      }

      if (!contextFinalized)
      {
        int ret;
        lock (contextMutex)
        {
          ret = NativeLifecycleFaultInjection.Invoke(
            NativeLifecycleCall.ContextFini, null, () => NativeRcl.rcl_context_fini(ref global_context));
          // rcl_context_fini either rejects the context without touching it, or cleans it up and
          // zeroes it even when a cleanup step fails. A zeroed context must never be finalized again.
          if (ret == (int)RCLReturnEnum.RCL_RET_OK || !global_context.HasImpl)
          {
            contextFinalized = true;
          }
        }

        if (ret != (int)RCLReturnEnum.RCL_RET_OK)
        {
          Exception contextError = Utils.CreateRclException(ret, Utils.PopRclErrorString());
          if (!contextFinalized)
          {
            AddException(ref attemptErrors, contextError);
            error = new AggregateException(attemptErrors);
            return NativeReleaseResult.RetryableFailure;
          }
          AddTerminalShutdownError(ref attemptErrors, contextError);
        }
      }

      shutdownPending = false;
      lastShutdownResult = shutdownTerminalErrors == null
        ? NativeReleaseResult.Succeeded
        : NativeReleaseResult.TerminalFailure;
      lastShutdownError = shutdownTerminalErrors == null ? null : new AggregateException(shutdownTerminalErrors);
      shutdownTerminalErrors = null;
      error = lastShutdownError;
      return lastShutdownResult;
    }

    /// <summary>Record an error from an irreversible shutdown step for this attempt and the final result.</summary>
    private static void AddTerminalShutdownError(ref List<Exception> attemptErrors, Exception error)
    {
      AddException(ref attemptErrors, error);
      AddException(ref shutdownTerminalErrors, error);
    }
  }
}
