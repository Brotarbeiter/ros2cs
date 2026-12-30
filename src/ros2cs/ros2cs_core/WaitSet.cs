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
// - Made wait set lifetime disposable.
// - Added disposed-state checks for spin and entity registration.
// - Removed the unused wrapper Clear method; resizing is the active spin path.
// - Removed the unused unbounded wait overload.
// - Pinned per-kind handle storage so rcl never retains a stack-local handle address.
// - Added a wait-set init fault-injection point and released a native wait set when the constructor fails.
// - Split entity registration and pinned storage helpers into partial files under waitset/.

using System;
using System.Runtime.InteropServices;

namespace ROS2
{
  internal enum AddResult
  {
    SUCCESS,
    FULL,
    // The wait set or target entity was disposed before it could be registered.
    DISPOSED
  }

  internal enum WaitSetEntityKind
  {
    Subscription,
    Client,
    Service
  }

  /// <summary>Disposable wrapper around rcl_wait_set_t used by Ros2cs spinning.</summary>
  /// <remarks>
  /// Ros2cs serializes public spin/shutdown paths with its wait-set mutex. This wrapper keeps
  /// its own mutex as a local ownership guard for finalizer cleanup and future internal callers.
  /// </remarks>
  internal partial class WaitSet : IDisposable
  {
    internal ulong SubscriptionCount {get { return Handle.size_of_subscriptions.ToUInt64(); }}

    internal ulong ClientCount {get { return Handle.size_of_clients.ToUInt64(); }}

    internal ulong ServiceCount {get { return Handle.size_of_services.ToUInt64(); }}

    private rcl_wait_set_t Handle;
    private readonly object mutex = new object();
    private volatile bool disposed;
    private rcl_subscription_t[] subscriptionStorage;
    private rcl_client_t[] clientStorage;
    private rcl_service_t[] serviceStorage;
    private GCHandle subscriptionStoragePin;
    private GCHandle clientStoragePin;
    private GCHandle serviceStoragePin;
    private int subscriptionStorageIndex;
    private int clientStorageIndex;
    private int serviceStorageIndex;
    private bool storageSynchronized = true;

    internal WaitSet(ref rcl_context_t context, rcl_allocator_t allocator)
    {
      Handle = NativeRcl.rcl_get_zero_initialized_wait_set();
      NativeLifecycleFault fault = NativeLifecycleFaultInjection.Decide(NativeLifecycleCall.WaitSetInit, null);
      int ret;
      bool nativeInitialized = false;
      if (fault == NativeLifecycleFault.RejectBeforeNativeCall)
      {
        ret = (int)RCLReturnEnum.RCL_RET_INVALID_ARGUMENT;
      }
      else if (fault == NativeLifecycleFault.FailBeforeNativeCall)
      {
        ret = (int)RCLReturnEnum.RCL_RET_ERROR;
      }
      else
      {
        ret = NativeRcl.rcl_wait_set_init(
          ref Handle,
          (UIntPtr)0, // subscriptions: resized before first spin
          (UIntPtr)0, // guard conditions: ros2cs does not register guard conditions
          (UIntPtr)0, // timers: ros2cs does not expose timers
          (UIntPtr)0, // clients: resized before first spin
          (UIntPtr)0, // services: resized before first spin
          (UIntPtr)0, // events: ros2cs does not register events
          ref context,
          allocator);
        nativeInitialized = ret == (int)RCLReturnEnum.RCL_RET_OK;
        if (fault == NativeLifecycleFault.FailAfterNativeCall)
        {
          ret = (int)RCLReturnEnum.RCL_RET_ERROR;
        }
      }

      if (ret != (int)RCLReturnEnum.RCL_RET_OK)
      {
        // A throwing constructor leaves no owner, so release a native wait set here instead of in the
        // finalizer, which could run after the context it was created for has been finalized.
        if (nativeInitialized)
        {
          NativeRcl.rcl_wait_set_fini(ref Handle);
        }
        disposed = true;
        GC.SuppressFinalize(this);
      }
      Utils.CheckReturnEnum(ret);
    }

    ~WaitSet()
    {
      Dispose(false);
    }

    /// <summary>Release the native wait set.</summary>
    public void Dispose()
    {
      Dispose(true);
      GC.SuppressFinalize(this);
    }

    /// <summary>Shared wait set disposal path used by explicit disposal and the finalizer.</summary>
    private void Dispose(bool disposing)
    {
      lock (mutex)
      {
        // Explicit shutdown disposes this internal type under Ros2cs waitSetMutex; finalizer cleanup is best-effort.
        if (disposed)
        {
          return;
        }

        try
        {
          int ret = NativeRcl.rcl_wait_set_fini(ref Handle);
          if (disposing)
          {
            Utils.CheckReturnEnum(ret);
          }
        }
        catch
        {
          if (disposing)
          {
            throw;
          }
        }
        finally
        {
          ReleaseHandleStorage();
          disposed = true;
        }
      }
    }

    /// <summary>
    /// Resize the wait set for the next spin and clear any previously registered entities.
    /// </summary>
    /// <remarks>
    /// The rcl wait set is rebuilt every spin from live entity snapshots. Even when the
    /// dimensions are unchanged, <c>rcl_wait_set_clear</c> removes stale native entries
    /// before the next TryAdd* sequence.
    /// </remarks>
    internal void Resize(ulong subscriptionCount, ulong clientCount, ulong serviceCount)
    {
      lock (mutex)
      {
        ThrowIfDisposed();
        if (storageSynchronized &&
            SubscriptionCount == subscriptionCount &&
            ClientCount == clientCount &&
            ServiceCount == serviceCount)
        {
          Utils.CheckReturnEnum(NativeRcl.rcl_wait_set_clear(ref Handle));
          ResetStorageCursors();
          return;
        }

        storageSynchronized = false;
        rcl_subscription_t[] newSubscriptionStorage = null;
        rcl_client_t[] newClientStorage = null;
        rcl_service_t[] newServiceStorage = null;
        GCHandle newSubscriptionStoragePin = default(GCHandle);
        GCHandle newClientStoragePin = default(GCHandle);
        GCHandle newServiceStoragePin = default(GCHandle);
        try
        {
          newSubscriptionStorage = CreatePinnedStorage<rcl_subscription_t>(
            subscriptionCount,
            out newSubscriptionStoragePin);
          newClientStorage = CreatePinnedStorage<rcl_client_t>(
            clientCount,
            out newClientStoragePin);
          newServiceStorage = CreatePinnedStorage<rcl_service_t>(
            serviceCount,
            out newServiceStoragePin);
        }
        catch
        {
          ReleasePin(ref newSubscriptionStoragePin);
          ReleasePin(ref newClientStoragePin);
          ReleasePin(ref newServiceStoragePin);
          throw;
        }

        try
        {
          Utils.CheckReturnEnum(NativeRcl.rcl_wait_set_clear(ref Handle));
          Utils.CheckReturnEnum(NativeRcl.rcl_wait_set_resize(
            ref Handle,
            (UIntPtr)subscriptionCount,
            (UIntPtr)0, // guard conditions are not registered by ros2cs
            (UIntPtr)0, // timers are not exposed by ros2cs
            (UIntPtr)clientCount,
            (UIntPtr)serviceCount,
            (UIntPtr)0)); // events are not registered by ros2cs
        }
        catch
        {
          ReleasePin(ref newSubscriptionStoragePin);
          ReleasePin(ref newClientStoragePin);
          ReleasePin(ref newServiceStoragePin);
          throw;
        }

        ReleaseHandleStorage();
        subscriptionStorage = newSubscriptionStorage;
        clientStorage = newClientStorage;
        serviceStorage = newServiceStorage;
        subscriptionStoragePin = newSubscriptionStoragePin;
        clientStoragePin = newClientStoragePin;
        serviceStoragePin = newServiceStoragePin;
        ResetStorageCursors();
        storageSynchronized = true;
      }
    }

    /// <summary>Wait for any registered entity to become ready or for the timeout to expire.</summary>
    /// <returns><c>true</c> when rcl reports readiness; <c>false</c> when rcl_wait times out.</returns>
    internal bool Wait(TimeSpan timeout)
    {
      lock (mutex)
      {
        ThrowIfDisposed();
        int ret = NativeRcl.rcl_wait(ref Handle, ToNanoseconds(timeout));
        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_TIMEOUT)
        {
          return false;
        }
        else
        {
          Utils.CheckReturnEnum(ret);
          return true;
        }
      }
    }

    /// <summary>Convert managed timeouts to rcl nanoseconds without silent overflow.</summary>
    internal static long ToNanoseconds(TimeSpan timeout)
    {
      // TimeSpan.Ticks are 100-ns units; rcl_wait expects nanoseconds.
      return checked(timeout.Ticks * 100L);
    }

    /// <summary>Reject wait set operations after shutdown has released the native handle.</summary>
    private void ThrowIfDisposed()
    {
      if (disposed)
      {
        throw new ObjectDisposedException(nameof(WaitSet));
      }
    }
  }
}
