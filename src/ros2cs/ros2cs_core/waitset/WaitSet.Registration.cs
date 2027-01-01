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
// - Split entity registration into waitset/WaitSet.Registration.cs.

using System;

namespace ROS2
{
  internal partial class WaitSet
  {
    /// <summary>
    /// Register a live subscription handle in the current wait set.
    /// </summary>
    /// <returns>
    /// <see cref="AddResult.SUCCESS"/> with the native index, <see cref="AddResult.FULL"/>
    /// when the resized wait set has no slot, or <see cref="AddResult.DISPOSED"/> if the
    /// wait set or subscription was disposed before registration.
    /// </returns>
    internal AddResult TryAddSubscription(ISubscriptionBase subscription, out ulong index)
    {
      lock (mutex)
      {
        if (disposed)
        {
          index = default(ulong);
          return AddResult.DISPOSED;
        }

        UIntPtr native_index = default(UIntPtr);
        int ret;
        // Entity locks prevent Dispose from finalizing handles while they are being registered.
        lock (subscription.Mutex)
        {
          if (subscription.IsDisposed)
          {
            index = default(ulong);
            return AddResult.DISPOSED;
          }

          if (!TryGetNextStorageSlot(subscriptionStorage, ref subscriptionStorageIndex, out int storageIndex))
          {
            index = default(ulong);
            return AddResult.FULL;
          }

          subscriptionStorage[storageIndex] = subscription.Handle;
          ret = NativeRcl.rcl_wait_set_add_subscription(
            ref Handle,
            ref subscriptionStorage[storageIndex],
            ref native_index
          );
          if ((RCLReturnEnum)ret != RCLReturnEnum.RCL_RET_OK)
          {
            subscriptionStorageIndex--;
          }
        }

        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_WAIT_SET_FULL)
        {
          index = default(ulong);
          return AddResult.FULL;
        }
        else
        {
          Utils.CheckReturnEnum(ret);
          index = native_index.ToUInt64();
          return AddResult.SUCCESS;
        }
      }
    }

    /// <summary>
    /// Register a live client handle in the current wait set.
    /// </summary>
    /// <returns>
    /// <see cref="AddResult.SUCCESS"/> with the native index, <see cref="AddResult.FULL"/>
    /// when the resized wait set has no slot, or <see cref="AddResult.DISPOSED"/> if the
    /// wait set or client was disposed before registration.
    /// </returns>
    internal AddResult TryAddClient(IClientBase client, out ulong index)
    {
      lock (mutex)
      {
        if (disposed)
        {
          index = default(ulong);
          return AddResult.DISPOSED;
        }

        UIntPtr native_index = default(UIntPtr);
        int ret;
        // Entity locks prevent Dispose from finalizing handles while they are being registered.
        lock (client.Mutex)
        {
          if (client.IsDisposed)
          {
            index = default(ulong);
            return AddResult.DISPOSED;
          }

          if (!TryGetNextStorageSlot(clientStorage, ref clientStorageIndex, out int storageIndex))
          {
            index = default(ulong);
            return AddResult.FULL;
          }

          clientStorage[storageIndex] = client.Handle;
          ret = NativeRcl.rcl_wait_set_add_client(
            ref Handle,
            ref clientStorage[storageIndex],
            ref native_index
          );
          if ((RCLReturnEnum)ret != RCLReturnEnum.RCL_RET_OK)
          {
            clientStorageIndex--;
          }
        }

        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_WAIT_SET_FULL)
        {
          index = default(ulong);
          return AddResult.FULL;
        }
        else
        {
          Utils.CheckReturnEnum(ret);
          index = native_index.ToUInt64();
          return AddResult.SUCCESS;
        }
      }
    }

    /// <summary>
    /// Register a live service handle in the current wait set.
    /// </summary>
    /// <returns>
    /// <see cref="AddResult.SUCCESS"/> with the native index, <see cref="AddResult.FULL"/>
    /// when the resized wait set has no slot, or <see cref="AddResult.DISPOSED"/> if the
    /// wait set or service was disposed before registration.
    /// </returns>
    internal AddResult TryAddService(IServiceBase service, out ulong index)
    {
      lock (mutex)
      {
        if (disposed)
        {
          index = default(ulong);
          return AddResult.DISPOSED;
        }

        UIntPtr native_index = default(UIntPtr);
        int ret;

        // Entity locks prevent Dispose from finalizing handles while they are being registered.
        lock (service.Mutex)
        {
          if (service.IsDisposed)
          {
            index = default(ulong);
            return AddResult.DISPOSED;
          }

          if (!TryGetNextStorageSlot(serviceStorage, ref serviceStorageIndex, out int storageIndex))
          {
            index = default(ulong);
            return AddResult.FULL;
          }

          serviceStorage[storageIndex] = service.Handle;
          ret = NativeRcl.rcl_wait_set_add_service(
            ref Handle,
            ref serviceStorage[storageIndex],
            ref native_index
          );
          if ((RCLReturnEnum)ret != RCLReturnEnum.RCL_RET_OK)
          {
            serviceStorageIndex--;
          }
        }

        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_WAIT_SET_FULL)
        {
          index = default(ulong);
          return AddResult.FULL;
        }
        else
        {
          Utils.CheckReturnEnum(ret);
          index = native_index.ToUInt64();
          return AddResult.SUCCESS;
        }
      }
    }

    /// <summary>Register a live guard condition handle in the current wait set.</summary>
    internal AddResult TryAddGuardCondition(GuardCondition guardCondition, out ulong index)
    {
      lock (mutex)
      {
        if (disposed)
        {
          index = default(ulong);
          return AddResult.DISPOSED;
        }

        UIntPtr native_index = default(UIntPtr);
        int ret;
        lock (guardCondition.Mutex)
        {
          if (guardCondition.IsDisposed)
          {
            index = default(ulong);
            return AddResult.DISPOSED;
          }

          if (!TryGetNextStorageSlot(guardConditionStorage, ref guardConditionStorageIndex, out int storageIndex))
          {
            index = default(ulong);
            return AddResult.FULL;
          }

          guardConditionStorage[storageIndex] = guardCondition.Handle;
          ret = NativeRcl.rcl_wait_set_add_guard_condition(
            ref Handle,
            ref guardConditionStorage[storageIndex],
            ref native_index
          );
          if ((RCLReturnEnum)ret != RCLReturnEnum.RCL_RET_OK)
          {
            guardConditionStorageIndex--;
          }
        }

        if ((RCLReturnEnum)ret == RCLReturnEnum.RCL_RET_WAIT_SET_FULL)
        {
          index = default(ulong);
          return AddResult.FULL;
        }
        else
        {
          Utils.CheckReturnEnum(ret);
          index = native_index.ToUInt64();
          return AddResult.SUCCESS;
        }
      }
    }
  }
}
