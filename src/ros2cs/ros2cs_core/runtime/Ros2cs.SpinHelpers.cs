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
// - Split direct-spin fallback configuration and per-entity dispatch helpers into runtime/Ros2cs.SpinHelpers.cs.

using System;
using System.Threading;

namespace ROS2
{
  public static partial class Ros2cs
  {
    /// <summary>Bounded fallback used by the Lyrical preview where rcl_wait can crash after repeated context cycling.</summary>
    private static void SleepForSpinTimeout(double timeoutSec)
    {
      if (timeoutSec <= 0)
      {
        return;
      }

      directSpinWakeEvent.WaitOne(TimeSpan.FromSeconds(timeoutSec));
    }

    /// <summary>Use a bounded direct take loop when explicitly requested or for known preview distro instability.</summary>
    private static bool ResolveDirectSpinFallback(out string reason)
    {
      string configuredFallback = Environment.GetEnvironmentVariable(DirectSpinFallbackEnvVar);
      if (IsTruthy(configuredFallback))
      {
        reason = DirectSpinFallbackEnvVar + "=" + configuredFallback;
        return true;
      }
      if (IsFalsy(configuredFallback))
      {
        reason = null;
        return false;
      }

      bool lyrical = String.Equals(
        Environment.GetEnvironmentVariable("ROS_DISTRO"),
        "lyrical",
        StringComparison.OrdinalIgnoreCase);
      reason = lyrical ? "ROS_DISTRO=lyrical" : null;
      return lyrical;
    }

    /// <summary>Emit the direct spin fallback mode once as informational runtime context.</summary>
    private static void LogDirectSpinFallback(string reason)
    {
      Ros2csLogger.GetInstance().LogInfo(
        reason + " detected; using direct spin fallback without rcl_wait. " +
        "Shutdown remains serialized, but callback delivery is bounded by the spin timeout.");
    }

    private static bool IsTruthy(string value)
    {
      return String.Equals(value, "direct", StringComparison.OrdinalIgnoreCase) ||
        String.Equals(value, "true", StringComparison.OrdinalIgnoreCase) ||
        String.Equals(value, "1", StringComparison.OrdinalIgnoreCase);
    }

    private static bool IsFalsy(string value)
    {
      return String.Equals(value, "waitset", StringComparison.OrdinalIgnoreCase) ||
        String.Equals(value, "false", StringComparison.OrdinalIgnoreCase) ||
        String.Equals(value, "0", StringComparison.OrdinalIgnoreCase);
    }

    /// <summary>Append entities from a concrete ros2cs node, ignoring foreign/disposed interface instances.</summary>
    private static void AppendNodeEntities(
      INode nodeInterface,
      ref ISubscriptionBase[] allSubscriptions,
      ref int subscriptionCount,
      ref IClientBase[] allClients,
      ref int clientCount,
      ref IServiceBase[] allServices,
      ref int serviceCount)
    {
      Node node = nodeInterface as Node;
      if (node == null)
      {
        return;
      }

      node.AppendEntities(
        ref allSubscriptions,
        ref subscriptionCount,
        ref allClients,
        ref clientCount,
        ref allServices,
        ref serviceCount);
    }

    /// <summary>Clear references held by a completed spin snapshot.</summary>
    private static void ClearSnapshot<T>(T[] snapshot, int count)
      where T : class
    {
      if (snapshot != null && count > 0)
      {
        Array.Clear(snapshot, 0, count);
      }
    }

    /// <summary>Run one subscription callback path without letting user exceptions abort the spin batch.</summary>
    private static void TryTakeMessage(ISubscriptionBase subscription)
    {
      TryTakeSubscriptionMessage(subscription);
    }

    /// <summary>Run one client response path without letting user exceptions abort the spin batch.</summary>
    private static void TryTakeMessage(IClientBase client)
    {
      TryTakeClientMessage(client);
    }

    /// <summary>Run one service callback path without letting user exceptions abort the spin batch.</summary>
    private static void TryTakeMessage(IServiceBase service)
    {
      TryTakeServiceMessage(service);
    }

    private static void TryTakeSubscriptionMessage(ISubscriptionBase subscription)
    {
      try
      {
        subscription.TakeMessage();
      }
      catch (Exception e)
      {
        LogTakeMessageException("subscription", subscription.Topic, e);
      }
    }

    private static void TryTakeClientMessage(IClientBase client)
    {
      try
      {
        client.TakeMessage();
      }
      catch (Exception e)
      {
        LogTakeMessageException("client", client.Topic, e);
      }
    }

    private static void TryTakeServiceMessage(IServiceBase service)
    {
      try
      {
        service.TakeMessage();
      }
      catch (Exception e)
      {
        LogTakeMessageException("service", service.Topic, e);
      }
    }

    private static void LogTakeMessageException(string entityKind, string topic, Exception e)
    {
      Ros2csLogger.GetInstance().LogError(
        "Unhandled exception while processing " + entityKind + " '" + topic + "': " + e);
    }

    /// <summary>Fail explicitly when a resized wait set cannot accept all collected entities.</summary>
    private static void ThrowIfWaitSetFull(AddResult result, string entityType)
    {
      if (result == AddResult.FULL)
      {
        throw new InvalidOperationException("No space for " + entityType + " in WaitSet");
      }
    }

    private static void ThrowIfWaitSetIndexMismatch(ulong index, int expectedIndex, string entityType)
    {
      if (index != (ulong)expectedIndex)
      {
        throw new InvalidOperationException(
          "WaitSet " + entityType + " index " + index + " did not match snapshot index " + expectedIndex);
      }
    }
  }
}
