// Copyright (c) 2026 Jianbin Liu.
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

using System;

namespace ROS2
{
  /// <summary>
  /// Thread-safe disposable wrapper around <c>rcl_guard_condition_t</c>.
  /// </summary>
  /// <remarks>
  /// <c>rcl_trigger_guard_condition</c> is not thread-safe with <c>rcl_guard_condition_fini</c>;
  /// this wrapper serializes <see cref="Trigger"/>, <see cref="TryTrigger"/>, and
  /// <see cref="Dispose"/> under a leaf mutex so triggering can race safely with disposal.
  /// Guard conditions created via <see cref="Ros2cs.CreateGuardCondition"/> are also disposed
  /// automatically by <see cref="Ros2cs.Shutdown"/> before context finalization.
  /// </remarks>
  internal sealed class GuardCondition : IDisposable
  {
    private readonly object mutex = new object();
    private readonly Action<GuardCondition> onDisposed;
    private rcl_guard_condition_t handle;
    private bool disposed;

    internal object Mutex
    {
      get { return mutex; }
    }

    internal rcl_guard_condition_t Handle
    {
      get
      {
        lock (mutex)
        {
          if (disposed)
          {
            throw new ObjectDisposedException(nameof(GuardCondition));
          }
          return handle;
        }
      }
    }

    /// <summary>Whether this guard condition has been disposed.</summary>
    public bool IsDisposed
    {
      get
      {
        lock (mutex)
        {
          return disposed;
        }
      }
    }

    internal GuardCondition(ref rcl_context_t context, Action<GuardCondition> onDisposed)
    {
      this.onDisposed = onDisposed;
      int ret = NativeRclInterface.rclcs_guard_condition_init(ref handle, ref context);
      if (ret != (int)RCLReturnEnum.RCL_RET_OK)
      {
        disposed = true;
        Utils.CheckReturnEnum(ret);
      }
    }

    /// <summary>Trigger the guard condition to wake any wait set waiting on it.</summary>
    public void Trigger()
    {
      lock (mutex)
      {
        if (disposed)
        {
          throw new ObjectDisposedException(nameof(GuardCondition));
        }
        Utils.CheckReturnEnum(NativeRcl.rcl_trigger_guard_condition(ref handle));
      }
    }

    /// <summary>Trigger the guard condition if still live, returning <c>false</c> when disposed or on error.</summary>
    public bool TryTrigger()
    {
      lock (mutex)
      {
        if (disposed)
        {
          return false;
        }
        int ret = NativeRcl.rcl_trigger_guard_condition(ref handle);
        if (ret != (int)RCLReturnEnum.RCL_RET_OK)
        {
          Utils.PopRclErrorString();
          return false;
        }
        return true;
      }
    }

    /// <summary>Finalize the native guard condition and unregister it from Ros2cs.</summary>
    public void Dispose()
    {
      bool shouldNotify = false;
      Exception finiError = null;
      // Serialize disposal with active rcl_wait calls via waitSetMutex; Trigger/TryTrigger only
      // acquire the leaf mutex so waiters and wakers cannot deadlock.
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (disposed)
          {
            return;
          }
          int ret = NativeRcl.rcl_guard_condition_fini(ref handle);
          disposed = true;
          shouldNotify = true;
          if (ret != (int)RCLReturnEnum.RCL_RET_OK)
          {
            finiError = Utils.CreateRclException(ret, Utils.PopRclErrorString());
          }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }

      if (shouldNotify && onDisposed != null)
      {
        onDisposed(this);
      }
      if (finiError != null)
      {
        throw finiError;
      }
    }
  }
}
