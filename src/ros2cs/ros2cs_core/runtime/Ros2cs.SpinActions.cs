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
  public static partial class Ros2cs
  {
    private static void AppendNodeActionEntities(
      INode nodeInterface,
      ref IActionClientSpinTarget[] targetClients,
      ref int clientCount,
      ref IActionServerSpinTarget[] targetServers,
      ref int serverCount)
    {
      Node node = nodeInterface as Node;
      if (node == null)
      {
        return;
      }
      node.AppendActionEntities(ref targetClients, ref clientCount, ref targetServers, ref serverCount);
    }

    private static void SumActionWaitSetCounts(
      ref IActionClientSpinTarget[] actionClients,
      ref int actionClientCount,
      ref IActionServerSpinTarget[] actionServers,
      ref int actionServerCount,
      ref ulong subCount,
      ref ulong guardCount,
      ref ulong timerCount,
      ref ulong cliCount,
      ref ulong srvCount)
    {
      int liveClients = 0;
      for (int i = 0; i < actionClientCount; i++)
      {
        if (actionClients[i].TryGetWaitSetCounts(out ActionWaitSetCounts c))
        {
          subCount += c.Subscriptions;
          guardCount += c.GuardConditions;
          timerCount += c.Timers;
          cliCount += c.Clients;
          srvCount += c.Services;
          actionClients[liveClients++] = actionClients[i];
        }
      }
      ClearSnapshotTail(actionClients, liveClients, actionClientCount);
      actionClientCount = liveClients;

      int liveServers = 0;
      for (int i = 0; i < actionServerCount; i++)
      {
        if (actionServers[i].TryGetWaitSetCounts(out ActionWaitSetCounts c))
        {
          subCount += c.Subscriptions;
          guardCount += c.GuardConditions;
          timerCount += c.Timers;
          cliCount += c.Clients;
          srvCount += c.Services;
          actionServers[liveServers++] = actionServers[i];
        }
      }
      ClearSnapshotTail(actionServers, liveServers, actionServerCount);
      actionServerCount = liveServers;
    }

    private static void RegisterActionEntities(
      WaitSet waitSet,
      IActionClientSpinTarget[] actionClients,
      ref int actionClientCount,
      IActionServerSpinTarget[] actionServers,
      ref int actionServerCount)
    {
      int registeredClients = 0;
      for (int i = 0; i < actionClientCount; i++)
      {
        AddResult result = waitSet.TryAddActionClient(actionClients[i]);
        ThrowIfWaitSetFull(result, "action client");
        if (result != AddResult.DISPOSED)
        {
          actionClients[registeredClients++] = actionClients[i];
        }
      }
      ClearSnapshotTail(actionClients, registeredClients, actionClientCount);
      actionClientCount = registeredClients;

      int registeredServers = 0;
      for (int i = 0; i < actionServerCount; i++)
      {
        AddResult result = waitSet.TryAddActionServer(actionServers[i]);
        ThrowIfWaitSetFull(result, "action server");
        if (result != AddResult.DISPOSED)
        {
          actionServers[registeredServers++] = actionServers[i];
        }
      }
      ClearSnapshotTail(actionServers, registeredServers, actionServerCount);
      actionServerCount = registeredServers;
    }

    private static void CaptureReadyActionEvents(
      WaitSet waitSet,
      IActionClientSpinTarget[] actionClients,
      int actionClientCount,
      ActionClientReadyState[] clientReady,
      IActionServerSpinTarget[] actionServers,
      int actionServerCount,
      ActionServerReadyState[] serverReady)
    {
      for (int i = 0; i < actionClientCount; i++)
      {
        if (!waitSet.TryGetActionClientReady(actionClients[i], out clientReady[i]))
        {
          clientReady[i] = default(ActionClientReadyState);
        }
      }
      for (int i = 0; i < actionServerCount; i++)
      {
        if (!waitSet.TryGetActionServerReady(actionServers[i], out serverReady[i]))
        {
          serverReady[i] = default(ActionServerReadyState);
        }
      }
    }

    private static void DispatchReadyActionEvents(
      IActionClientSpinTarget[] actionClients,
      int actionClientCount,
      ActionClientReadyState[] clientReady,
      IActionServerSpinTarget[] actionServers,
      int actionServerCount,
      ActionServerReadyState[] serverReady,
      bool directDrain)
    {
      for (int i = 0; i < actionClientCount; i++)
      {
        IActionClientSpinTarget target = actionClients[i];
        try
        {
          if (directDrain) { target.TakePendingEvents(); }
          else if (clientReady != null && (HasAnyReady(clientReady[i]) || target.HasPendingTerminalDrain))
          {
            target.ProcessReadyEvents(clientReady[i]);
          }
        }
        catch (Exception e)
        {
          LogTakeMessageException("action client", target.ActionName, e);
        }
      }
      for (int i = 0; i < actionServerCount; i++)
      {
        IActionServerSpinTarget target = actionServers[i];
        try
        {
          if (directDrain) { target.TakePendingEvents(); }
          else if (serverReady != null && HasAnyReady(serverReady[i])) { target.ProcessReadyEvents(serverReady[i]); }
        }
        catch (Exception e)
        {
          LogTakeMessageException("action server", target.ActionName, e);
        }
      }
    }

    private static bool HasAnyReady(ActionClientReadyState s) =>
      s.FeedbackReady || s.StatusReady || s.GoalResponseReady || s.CancelResponseReady || s.ResultResponseReady;

    private static bool HasAnyReady(ActionServerReadyState s) =>
      s.GoalRequestReady || s.CancelRequestReady || s.ResultRequestReady || s.GoalExpired;

    private static void ClearSnapshotTail<T>(T[] array, int start, int length) where T : class
    {
      if (array != null && start < length)
      {
        Array.Clear(array, start, length - start);
      }
    }
  }
}
