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
using System.Runtime.InteropServices;

namespace ROS2
{
  internal partial class WaitSet
  {
    private rcl_action_client_t[] actionClientStorage;
    private rcl_action_server_t[] actionServerStorage;
    private GCHandle actionClientStoragePin;
    private GCHandle actionServerStoragePin;
    private int actionClientStorageIndex;
    private int actionServerStorageIndex;

    internal void Resize(
      ulong subscriptionCount,
      ulong clientCount,
      ulong serviceCount,
      ulong guardConditionCount,
      ulong timerCount,
      ulong actionClientCount,
      ulong actionServerCount)
    {
      lock (mutex)
      {
        ThrowIfDisposed();
        if (storageSynchronized &&
            SubscriptionCount == subscriptionCount &&
            ClientCount == clientCount &&
            ServiceCount == serviceCount &&
            Handle.size_of_guard_conditions.ToUInt64() == guardConditionCount &&
            Handle.size_of_timers.ToUInt64() == timerCount &&
            (ulong)(actionClientStorage == null ? 0 : actionClientStorage.Length) == actionClientCount &&
            (ulong)(actionServerStorage == null ? 0 : actionServerStorage.Length) == actionServerCount)
        {
          Utils.CheckReturnEnum(NativeRcl.rcl_wait_set_clear(ref Handle));
          ResetStorageCursors();
          return;
        }

        storageSynchronized = false;
        rcl_subscription_t[] newSub = null;
        rcl_guard_condition_t[] newGuard = null;
        rcl_client_t[] newCli = null;
        rcl_service_t[] newSrv = null;
        rcl_action_client_t[] newActCli = null;
        rcl_action_server_t[] newActSrv = null;
        GCHandle newSubPin = default(GCHandle);
        GCHandle newGuardPin = default(GCHandle);
        GCHandle newCliPin = default(GCHandle);
        GCHandle newSrvPin = default(GCHandle);
        GCHandle newActCliPin = default(GCHandle);
        GCHandle newActSrvPin = default(GCHandle);
        try
        {
          newSub = CreatePinnedStorage<rcl_subscription_t>(subscriptionCount, out newSubPin);
          newGuard = CreatePinnedStorage<rcl_guard_condition_t>(guardConditionCount, out newGuardPin);
          newCli = CreatePinnedStorage<rcl_client_t>(clientCount, out newCliPin);
          newSrv = CreatePinnedStorage<rcl_service_t>(serviceCount, out newSrvPin);
          newActCli = CreatePinnedStorage<rcl_action_client_t>(actionClientCount, out newActCliPin);
          newActSrv = CreatePinnedStorage<rcl_action_server_t>(actionServerCount, out newActSrvPin);
          Utils.CheckReturnEnum(NativeRcl.rcl_wait_set_clear(ref Handle));
          Utils.CheckReturnEnum(NativeRcl.rcl_wait_set_resize(
            ref Handle,
            (UIntPtr)subscriptionCount,
            (UIntPtr)guardConditionCount,
            (UIntPtr)timerCount,
            (UIntPtr)clientCount,
            (UIntPtr)serviceCount,
            (UIntPtr)0));
        }
        catch
        {
          ReleasePin(ref newSubPin);
          ReleasePin(ref newGuardPin);
          ReleasePin(ref newCliPin);
          ReleasePin(ref newSrvPin);
          ReleasePin(ref newActCliPin);
          ReleasePin(ref newActSrvPin);
          throw;
        }

        ReleaseHandleStorage();
        subscriptionStorage = newSub;
        guardConditionStorage = newGuard;
        clientStorage = newCli;
        serviceStorage = newSrv;
        actionClientStorage = newActCli;
        actionServerStorage = newActSrv;
        subscriptionStoragePin = newSubPin;
        guardConditionStoragePin = newGuardPin;
        clientStoragePin = newCliPin;
        serviceStoragePin = newSrvPin;
        actionClientStoragePin = newActCliPin;
        actionServerStoragePin = newActSrvPin;
        ResetStorageCursors();
        storageSynchronized = true;
      }
    }

    private void ResetActionStorage()
    {
      actionClientStorageIndex = 0;
      actionServerStorageIndex = 0;
    }

    private void ReleaseActionStorage()
    {
      ReleasePin(ref actionClientStoragePin);
      ReleasePin(ref actionServerStoragePin);
      actionClientStorage = null;
      actionServerStorage = null;
      ResetActionStorage();
    }

    internal AddResult TryAddActionClient(IActionClientBase actionClient)
    {
      lock (mutex)
      {
        if (disposed) { return AddResult.DISPOSED; }
        int ret;
        lock (actionClient.Mutex)
        {
          if (actionClient.IsDisposed) { return AddResult.DISPOSED; }
          if (!TryGetNextStorageSlot(actionClientStorage, ref actionClientStorageIndex, out int slot))
          {
            return AddResult.FULL;
          }
          actionClientStorage[slot] = actionClient.Handle;
          ret = NativeRclActions.rcl_action_wait_set_add_action_client(
            ref Handle, ref actionClientStorage[slot], out _, out _);
          if (ret != RclActionRet.Ok)
          {
            actionClientStorageIndex--;
          }
        }
        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_WAIT_SET_FULL) { return AddResult.FULL; }
        Utils.CheckReturnEnum(ret);
        return AddResult.SUCCESS;
      }
    }

    internal AddResult TryAddActionServer(IActionServerBase actionServer)
    {
      lock (mutex)
      {
        if (disposed) { return AddResult.DISPOSED; }
        int ret;
        lock (actionServer.Mutex)
        {
          if (actionServer.IsDisposed) { return AddResult.DISPOSED; }
          if (!TryGetNextStorageSlot(actionServerStorage, ref actionServerStorageIndex, out int slot))
          {
            return AddResult.FULL;
          }
          actionServerStorage[slot] = actionServer.Handle;
          ret = NativeRclActions.rcl_action_wait_set_add_action_server(
            ref Handle, ref actionServerStorage[slot], out _);
          if (ret != RclActionRet.Ok)
          {
            actionServerStorageIndex--;
          }
        }
        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_WAIT_SET_FULL) { return AddResult.FULL; }
        Utils.CheckReturnEnum(ret);
        return AddResult.SUCCESS;
      }
    }

    internal bool TryGetActionClientReady(IActionClientBase actionClient, out ActionClientReadyState ready)
    {
      lock (mutex)
      {
        ready = default(ActionClientReadyState);
        if (disposed) { return false; }
        lock (actionClient.Mutex)
        {
          if (actionClient.IsDisposed) { return false; }
          rcl_action_client_t handle = actionClient.Handle;
          int ret = NativeRclActions.rclcs_action_client_get_entities_ready(
            ref Handle, ref handle, out byte fb, out byte st, out byte gr, out byte cr, out byte rr);
          if (ret != RclActionRet.Ok) { return false; }
          ready = new ActionClientReadyState
          {
            FeedbackReady = fb != 0,
            StatusReady = st != 0,
            GoalResponseReady = gr != 0,
            CancelResponseReady = cr != 0,
            ResultResponseReady = rr != 0
          };
          return ready.FeedbackReady || ready.StatusReady || ready.GoalResponseReady
            || ready.CancelResponseReady || ready.ResultResponseReady;
        }
      }
    }

    internal bool TryGetActionServerReady(IActionServerBase actionServer, out ActionServerReadyState ready)
    {
      lock (mutex)
      {
        ready = default(ActionServerReadyState);
        if (disposed) { return false; }
        lock (actionServer.Mutex)
        {
          if (actionServer.IsDisposed) { return false; }
          rcl_action_server_t handle = actionServer.Handle;
          int ret = NativeRclActions.rclcs_action_server_get_entities_ready(
            ref Handle, ref handle, out byte gr, out byte cr, out byte rr, out byte exp);
          if (ret != RclActionRet.Ok) { return false; }
          ready = new ActionServerReadyState
          {
            GoalRequestReady = gr != 0,
            CancelRequestReady = cr != 0,
            ResultRequestReady = rr != 0,
            GoalExpired = exp != 0
          };
          return ready.GoalRequestReady || ready.CancelRequestReady || ready.ResultRequestReady || ready.GoalExpired;
        }
      }
    }
  }
}
