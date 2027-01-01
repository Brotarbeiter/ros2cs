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
// - Serialized wait set access, isolated per-entity callbacks, and reused thread-local snapshots.
// - Added bounded direct spin fallback for preview distributions where rcl_wait is unstable.
// - Rejected NaN and infinite spin timeout values in ValidateSpinTimeout.
// - Split Ros2cs spin loop implementation into runtime/Ros2cs.Spin.cs.

using System;
using System.Collections.Generic;
using System.Threading;

namespace ROS2
{
  public static partial class Ros2cs
  {
    /// <summary> Spin on a single node </summary>
    /// <remarks> Spin should be called in a dedicate spinning thread in your
    /// application layer since it runs in a blocking infinite loop. Will return when some work is
    /// executed (a callback for each subscription that received a message) or after a timeout.
    /// Note that you don't need to spin if you are only publishing (like in ros2).
    /// Only subscriptions are executed currently, no timers or other executables.
    /// Shutdown triggers <see cref="WakeSpin"/> to interrupt in-flight waits and idle empty-node
    /// sleeps promptly instead of waiting for timeoutSec. </remarks>
    /// <param name="node"> A node to spin on </param>
    /// <param name="timeoutSec"> Maximum time to wait for execution item (e. g. subscription) </param>
    public static void Spin(INode node, double timeoutSec = 0.1)
    {
      ValidateSpinTimeout(timeoutSec);
      while (initialized)
      {
        long wakeGeneration = ReadEmptySpinWakeGeneration();
        if (!SpinOnce(node, timeoutSec))
        {
          // No entities registered; wait interruptibly so WakeSpin/Shutdown exit promptly.
          SleepForEmptySpin(wakeGeneration, timeoutSec);
        }
      }
    }

    /// <summary> Spin overload for multiple nodes </summary>
    /// <remarks> This overload saves on implicit List creation. Shutdown triggers
    /// <see cref="WakeSpin"/> to interrupt in-flight waits and idle empty-node sleeps promptly
    /// instead of waiting for timeoutSec. </remarks>
    /// <see cref="Spin(INode,double)"/>
    public static void Spin(List<INode> nodes, double timeoutSec = 0.1)
    {
      ValidateSpinTimeout(timeoutSec);
      while (initialized)
      {
        long wakeGeneration = ReadEmptySpinWakeGeneration();
        if (!SpinOnce(nodes, timeoutSec))
        {
          // No entities registered; wait interruptibly so WakeSpin/Shutdown exit promptly.
          SleepForEmptySpin(wakeGeneration, timeoutSec);
        }
      }
    }

    /// <summary> Spin only once </summary>
    /// <remarks> This overload is meant for when the while loop is better to
    /// handle in the application layer. </remarks>
    /// <returns> Whether the wait set was populated and waited on. Timeout with entities returns true. </returns>
    /// <see cref="Spin(INode,double)"/>
    public static bool SpinOnce(INode node, double timeoutSec = 0.1)
    {
      ValidateSpinTimeout(timeoutSec);
      return SpinOnceCore(node, null, timeoutSec);
    }

    /// <summary> SpinOnce overload for multiple nodes </summary>
    /// <remarks> This overload saves on implicit List creation. Shutdown triggers
    /// <see cref="WakeSpin"/> to interrupt in-flight waits promptly instead of waiting for
    /// timeoutSec. </remarks>
    /// <returns> Whether the wait set was populated and waited on. Timeout with entities returns true. </returns>
    /// <see cref="SpinOnce(INode,double)"/>
    public static bool SpinOnce(List<INode> nodes, double timeoutSec = 0.1)
    {
      ValidateSpinTimeout(timeoutSec);
      return SpinOnceCore(null, nodes, timeoutSec);
    }

    private static void ValidateSpinTimeout(double timeoutSec)
    {
      if (double.IsNaN(timeoutSec) || double.IsInfinity(timeoutSec) || timeoutSec < 0)
      {
        throw new ArgumentOutOfRangeException(nameof(timeoutSec));
      }
    }

    /// <summary>Shared spin path for single-node and multi-node public overloads.</summary>
    private static bool SpinOnceCore(INode singleNode, List<INode> nodes, double timeoutSec)
    {
      bool useThreadStaticSnapshot = spinInvocationDepth == 0;
      spinInvocationDepth++;
      ISubscriptionBase[] allSubscriptions = useThreadStaticSnapshot
        ? spinSubscriptionSnapshot
        : null;
      IClientBase[] allClients = useThreadStaticSnapshot ? spinClientSnapshot : null;
      IServiceBase[] allServices = useThreadStaticSnapshot ? spinServiceSnapshot : null;
      IActionClientSpinTarget[] allActionClients = null;
      IActionServerSpinTarget[] allActionServers = null;
      ActionClientReadyState[] actionClientReady = null;
      ActionServerReadyState[] actionServerReady = null;
      int subscriptionCount = 0;
      int clientCount = 0;
      int serviceCount = 0;
      int actionClientCount = 0;
      int actionServerCount = 0;
      string directSpinFallbackLogReason = null;

      try
      {
        lock (mutex)
        {
          if (!initialized)
          {
            return false;
          }

          // Snapshot entity collections under the global/node locks, then release them before waiting.
          if (singleNode != null)
          {
            AppendNodeEntities(
              singleNode,
              ref allSubscriptions,
              ref subscriptionCount,
              ref allClients,
              ref clientCount,
              ref allServices,
              ref serviceCount);
            AppendNodeActionEntities(
              singleNode,
              ref allActionClients,
              ref actionClientCount,
              ref allActionServers,
              ref actionServerCount);
          }
          else
          {
            foreach (INode nodeInterface in nodes)
            {
              AppendNodeEntities(
                nodeInterface,
                ref allSubscriptions,
                ref subscriptionCount,
                ref allClients,
                ref clientCount,
                ref allServices,
                ref serviceCount);
              AppendNodeActionEntities(
                nodeInterface,
                ref allActionClients,
                ref actionClientCount,
                ref allActionServers,
                ref actionServerCount);
            }
          }
        }

        Action snapshotReadyHook = SpinSnapshotReadyHookForTests;
        if (snapshotReadyHook != null)
        {
          snapshotReadyHook();
        }

        if (subscriptionCount == 0 && clientCount == 0 && serviceCount == 0
            && actionClientCount == 0 && actionServerCount == 0)
        {
          return false;
        }

        bool success;
        lock (waitSetMutex)
        {
          if (!initialized)
          {
            return false;
          }

          if (useDirectSpinFallback)
          {
            if (Interlocked.Exchange(ref directSpinFallbackLogged, 1) == 0)
            {
              directSpinFallbackLogReason = directSpinFallbackReason;
            }
            try
            {
              directSpinWaitActive = true;
              SleepForSpinTimeout(timeoutSec);
              success = true;
            }
            finally
            {
              directSpinWaitActive = false;
            }
          }
          else
          {
            if (WaitSet == null)
            {
              return false;
            }

            GuardCondition wakeGuard = spinWakeupGuardCondition;
            ulong totalSub = (ulong)subscriptionCount;
            ulong totalGuard = wakeGuard != null ? 1UL : 0UL;
            ulong totalTimer = 0;
            ulong totalCli = (ulong)clientCount;
            ulong totalSrv = (ulong)serviceCount;
            SumActionWaitSetCounts(
              ref allActionClients, ref actionClientCount,
              ref allActionServers, ref actionServerCount,
              ref totalSub, ref totalGuard, ref totalTimer, ref totalCli, ref totalSrv);
            WaitSet.Resize(
              totalSub,
              totalCli,
              totalSrv,
              totalGuard,
              totalTimer,
              (ulong)actionClientCount,
              (ulong)actionServerCount
            );
            if (wakeGuard != null)
            {
              AddResult guardResult = WaitSet.TryAddGuardCondition(wakeGuard, out _);
              ThrowIfWaitSetFull(guardResult, "guard_condition");
            }
            int registeredSubscriptionCount = 0;
            for (int i = 0; i < subscriptionCount; i++)
            {
              ISubscriptionBase subscription = allSubscriptions[i];
              AddResult result = WaitSet.TryAddSubscription(subscription, out ulong index);
              ThrowIfWaitSetFull(result, "subscription");
              if (result == AddResult.DISPOSED)
              {
                allSubscriptions[i] = null;
                continue;
              }
              ThrowIfWaitSetIndexMismatch(index, registeredSubscriptionCount, "subscription");
              allSubscriptions[registeredSubscriptionCount++] = subscription;
            }
            if (allSubscriptions != null && registeredSubscriptionCount < subscriptionCount)
            {
              Array.Clear(allSubscriptions, registeredSubscriptionCount, subscriptionCount - registeredSubscriptionCount);
            }
            subscriptionCount = registeredSubscriptionCount;
            int registeredClientCount = 0;
            for (int i = 0; i < clientCount; i++)
            {
              IClientBase client = allClients[i];
              AddResult result = WaitSet.TryAddClient(client, out ulong index);
              ThrowIfWaitSetFull(result, "client");
              if (result == AddResult.DISPOSED)
              {
                allClients[i] = null;
                continue;
              }
              ThrowIfWaitSetIndexMismatch(index, registeredClientCount, "client");
              allClients[registeredClientCount++] = client;
            }
            if (allClients != null && registeredClientCount < clientCount)
            {
              Array.Clear(allClients, registeredClientCount, clientCount - registeredClientCount);
            }
            clientCount = registeredClientCount;
            int registeredServiceCount = 0;
            for (int i = 0; i < serviceCount; i++)
            {
              IServiceBase service = allServices[i];
              AddResult result = WaitSet.TryAddService(service, out ulong index);
              ThrowIfWaitSetFull(result, "service");
              if (result == AddResult.DISPOSED)
              {
                allServices[i] = null;
                continue;
              }
              ThrowIfWaitSetIndexMismatch(index, registeredServiceCount, "service");
              allServices[registeredServiceCount++] = service;
            }
            if (allServices != null && registeredServiceCount < serviceCount)
            {
              Array.Clear(allServices, registeredServiceCount, serviceCount - registeredServiceCount);
            }
            serviceCount = registeredServiceCount;
            RegisterActionEntities(
              WaitSet,
              allActionClients, ref actionClientCount,
              allActionServers, ref actionServerCount);
            if (subscriptionCount == 0 && clientCount == 0 && serviceCount == 0
                && actionClientCount == 0 && actionServerCount == 0)
            {
              return false;
            }
            bool pendingTerminalDrain = false;
            for (int i = 0; i < actionClientCount; i++)
            {
              if (allActionClients[i].HasPendingTerminalDrain)
              {
                pendingTerminalDrain = true;
                break;
              }
            }
            TimeSpan waitTimeout = pendingTerminalDrain ? TimeSpan.Zero : TimeSpan.FromSeconds(timeoutSec);
            try
            {
              waitSetWaitActive = true;
              success = WaitSet.Wait(waitTimeout);
            }
            catch (WaitSetEmptyException)
            {
              return false;
            }
            finally
            {
              waitSetWaitActive = false;
            }
            if (success)
            {
              subscriptionCount = WaitSet.CompactReady(
                allSubscriptions, subscriptionCount, WaitSetEntityKind.Subscription);
              clientCount = WaitSet.CompactReady(
                allClients, clientCount, WaitSetEntityKind.Client);
              serviceCount = WaitSet.CompactReady(
                allServices, serviceCount, WaitSetEntityKind.Service);
              if (actionClientCount > 0)
              {
                actionClientReady = new ActionClientReadyState[actionClientCount];
              }
              if (actionServerCount > 0)
              {
                actionServerReady = new ActionServerReadyState[actionServerCount];
              }
              CaptureReadyActionEvents(
                WaitSet,
                allActionClients, actionClientCount, actionClientReady,
                allActionServers, actionServerCount, actionServerReady);
            }
            else if (pendingTerminalDrain)
            {
              // Multi-node concurrent Spin can consume the global WakeSpin guard; ensure pending drains still run.
              ClearSnapshot(allSubscriptions, subscriptionCount);
              ClearSnapshot(allClients, clientCount);
              ClearSnapshot(allServices, serviceCount);
              subscriptionCount = 0;
              clientCount = 0;
              serviceCount = 0;
              ClearSnapshotTail(allActionServers, 0, actionServerCount);
              actionServerCount = 0;
              if (actionClientCount > 0)
              {
                actionClientReady = new ActionClientReadyState[actionClientCount];
              }
              success = true;
            }
          }
        }

        if (directSpinFallbackLogReason != null)
        {
          LogDirectSpinFallback(directSpinFallbackLogReason);
        }

        if (success)
        {
          if (!Ros2cs.Ok())
          {
            return false;
          }

          // Mark callback execution so synchronous client calls can fail fast instead of blocking spin.
          spinCallbackDepth++;
          try
          {
            // Sequential processing. Isolate each entity so one user callback cannot stop the whole batch.
            for (int i = 0; i < subscriptionCount; i++)
            {
              TryTakeMessage(allSubscriptions[i]);
            }
            for (int i = 0; i < clientCount; i++)
            {
              TryTakeMessage(allClients[i]);
            }
            for (int i = 0; i < serviceCount; i++)
            {
              TryTakeMessage(allServices[i]);
            }
            DispatchReadyActionEvents(
              allActionClients, actionClientCount, actionClientReady,
              allActionServers, actionServerCount, actionServerReady,
              useDirectSpinFallback);
          }
          finally
          {
            spinCallbackDepth--;
          }
        }
        return true;
      }
      finally
      {
        ClearSnapshot(allSubscriptions, subscriptionCount);
        ClearSnapshot(allClients, clientCount);
        ClearSnapshot(allServices, serviceCount);
        if (useThreadStaticSnapshot)
        {
          spinSubscriptionSnapshot = allSubscriptions;
          spinClientSnapshot = allClients;
          spinServiceSnapshot = allServices;
        }
        spinInvocationDepth--;
      }
    }
  }
}
