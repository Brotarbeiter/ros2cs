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
// - Split pinned handle storage and readiness compaction helpers into waitset/WaitSet.Storage.cs.

using System;
using System.Runtime.InteropServices;

namespace ROS2
{
  internal partial class WaitSet
  {
    /// <summary>Return the managed storage address used for a registered handle slot.</summary>
    internal IntPtr GetManagedHandleAddress(WaitSetEntityKind kind, ulong index)
    {
      lock (mutex)
      {
        return GetStorageAddress(kind, index);
      }
    }

    /// <summary>Return the native wait-set slot address for a registered handle index.</summary>
    internal IntPtr GetNativeHandleAddress(WaitSetEntityKind kind, ulong index)
    {
      lock (mutex)
      {
        if (disposed)
        {
          return IntPtr.Zero;
        }

        IntPtr slots = GetNativeSlots(kind);
        if (slots == IntPtr.Zero ||
            index >= GetNativeCapacity(kind) ||
            index > (ulong)(Int32.MaxValue / IntPtr.Size))
        {
          return IntPtr.Zero;
        }
        return Marshal.ReadIntPtr(slots, checked((int)index * IntPtr.Size));
      }
    }

    /// <summary>Compact a snapshot to entities whose native wait-set slots are ready.</summary>
    internal int CompactReady<T>(T[] entities, int count, WaitSetEntityKind kind)
      where T : class
    {
      if (count == 0)
      {
        return 0;
      }

      lock (mutex)
      {
        if (disposed)
        {
          Array.Clear(entities, 0, count);
          return 0;
        }

        IntPtr slots = GetNativeSlots(kind);
        ulong capacity = GetNativeCapacity(kind);
        if (slots == IntPtr.Zero ||
            (ulong)count > capacity ||
            count > Int32.MaxValue / IntPtr.Size)
        {
          Array.Clear(entities, 0, count);
          return 0;
        }

        int readyCount = 0;
        for (int i = 0; i < count; i++)
        {
          if (Marshal.ReadIntPtr(slots, checked(i * IntPtr.Size)) != IntPtr.Zero)
          {
            if (readyCount != i)
            {
              entities[readyCount] = entities[i];
            }
            readyCount++;
          }
        }

        if (readyCount != count)
        {
          Array.Clear(entities, readyCount, count - readyCount);
        }
        return readyCount;
      }
    }

    private static T[] CreatePinnedStorage<T>(ulong count, out GCHandle pin) where T : struct
    {
      if (count > Int32.MaxValue)
      {
        throw new ArgumentOutOfRangeException(nameof(count));
      }

      T[] storage = new T[checked((int)count)];
      pin = default(GCHandle);
      if (storage.Length > 0)
      {
        pin = GCHandle.Alloc(storage, GCHandleType.Pinned);
      }
      return storage;
    }

    private static bool TryGetNextStorageSlot<T>(T[] storage, ref int cursor, out int index)
    {
      if (storage == null || cursor >= storage.Length)
      {
        index = default(int);
        return false;
      }

      index = cursor++;
      return true;
    }

    private IntPtr GetStorageAddress(WaitSetEntityKind kind, ulong index)
    {
      if (index > Int32.MaxValue)
      {
        return IntPtr.Zero;
      }

      int elementIndex = checked((int)index);
      switch (kind)
      {
        case WaitSetEntityKind.Subscription:
          return GetArrayElementAddress(subscriptionStoragePin, subscriptionStorage, elementIndex);
        case WaitSetEntityKind.GuardCondition:
          return GetArrayElementAddress(guardConditionStoragePin, guardConditionStorage, elementIndex);
        case WaitSetEntityKind.Client:
          return GetArrayElementAddress(clientStoragePin, clientStorage, elementIndex);
        case WaitSetEntityKind.Service:
          return GetArrayElementAddress(serviceStoragePin, serviceStorage, elementIndex);
        default:
          throw new ArgumentOutOfRangeException(nameof(kind));
      }
    }

    private IntPtr GetNativeSlots(WaitSetEntityKind kind)
    {
      switch (kind)
      {
        case WaitSetEntityKind.Subscription:
          return Handle.subscriptions;
        case WaitSetEntityKind.GuardCondition:
          return Handle.guard_conditions;
        case WaitSetEntityKind.Client:
          return Handle.clients;
        case WaitSetEntityKind.Service:
          return Handle.services;
        default:
          throw new ArgumentOutOfRangeException(nameof(kind));
      }
    }

    private ulong GetNativeCapacity(WaitSetEntityKind kind)
    {
      switch (kind)
      {
        case WaitSetEntityKind.Subscription:
          return Handle.size_of_subscriptions.ToUInt64();
        case WaitSetEntityKind.GuardCondition:
          return Handle.size_of_guard_conditions.ToUInt64();
        case WaitSetEntityKind.Client:
          return Handle.size_of_clients.ToUInt64();
        case WaitSetEntityKind.Service:
          return Handle.size_of_services.ToUInt64();
        default:
          throw new ArgumentOutOfRangeException(nameof(kind));
      }
    }

    private static IntPtr GetArrayElementAddress<T>(GCHandle pin, T[] storage, int index) where T : struct
    {
      if (!pin.IsAllocated || storage == null || index < 0 || index >= storage.Length)
      {
        return IntPtr.Zero;
      }
      return IntPtr.Add(pin.AddrOfPinnedObject(), checked(index * Marshal.SizeOf(typeof(T))));
    }

    private void ResetStorageCursors()
    {
      subscriptionStorageIndex = 0;
      guardConditionStorageIndex = 0;
      clientStorageIndex = 0;
      serviceStorageIndex = 0;
      ResetActionStorage();
    }

    private void ReleaseHandleStorage()
    {
      ReleasePin(ref subscriptionStoragePin);
      ReleasePin(ref guardConditionStoragePin);
      ReleasePin(ref clientStoragePin);
      ReleasePin(ref serviceStoragePin);
      subscriptionStorage = null;
      guardConditionStorage = null;
      clientStorage = null;
      serviceStorage = null;
      storageSynchronized = false;
      ReleaseActionStorage();
      ResetStorageCursors();
    }

    private static void ReleasePin(ref GCHandle pin)
    {
      if (pin.IsAllocated)
      {
        pin.Free();
      }
      pin = default(GCHandle);
    }
  }
}
