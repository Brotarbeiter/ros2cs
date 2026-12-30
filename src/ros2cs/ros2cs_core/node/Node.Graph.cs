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
// - Split ROS graph query and discovery helpers into node/Node.Graph.cs.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

namespace ROS2
{
  public partial class Node
  {
    /// <summary> Count publishers currently visible for a topic in this node's local ROS graph cache. </summary>
    /// <see cref="INode.CountPublishers"/>
    public int CountPublishers(string topicName)
    {
      lock (mutex)
      {
        ThrowIfNodeNotUsable("query publisher count");

        UIntPtr count = UIntPtr.Zero;
        Utils.CheckReturnEnum(NativeRcl.rcl_count_publishers(ref nodeHandle, topicName, ref count));
        // rcl returns size_t; checked keeps a theoretically huge graph from truncating to int.
        return checked((int)count.ToUInt64());
      }
    }

    /// <summary> Count subscribers currently visible for a topic in this node's local ROS graph cache. </summary>
    /// <see cref="INode.CountSubscribers"/>
    public int CountSubscribers(string topicName)
    {
      lock (mutex)
      {
        ThrowIfNodeNotUsable("query subscriber count");

        UIntPtr count = UIntPtr.Zero;
        Utils.CheckReturnEnum(NativeRcl.rcl_count_subscribers(ref nodeHandle, topicName, ref count));
        // rcl returns size_t; checked keeps a theoretically huge graph from truncating to int.
        return checked((int)count.ToUInt64());
      }
    }

    /// <summary> Wait up to a bounded timeout for a publisher to become visible for a topic. </summary>
    /// <see cref="INode.TryWaitForPublisher"/>
    public bool TryWaitForPublisher(string topicName, TimeSpan timeout)
    {
      return TryWaitForGraphCondition(() => CountPublishers(topicName) > 0, timeout);
    }

    /// <summary> Wait up to a bounded timeout for a subscriber to become visible for a topic. </summary>
    /// <see cref="INode.TryWaitForSubscriber"/>
    public bool TryWaitForSubscriber(string topicName, TimeSpan timeout)
    {
      return TryWaitForGraphCondition(() => CountSubscribers(topicName) > 0, timeout);
    }

    /// <summary>Poll a ROS graph condition until it succeeds or the timeout elapses.</summary>
    private static bool TryWaitForGraphCondition(Func<bool> condition, TimeSpan timeout)
    {
      if (timeout < TimeSpan.Zero)
      {
        throw new ArgumentOutOfRangeException(nameof(timeout));
      }

      Stopwatch timer = Stopwatch.StartNew();
      while (true)
      {
        if (condition())
        {
          return true;
        }

        TimeSpan remaining = timeout - timer.Elapsed;
        if (remaining <= TimeSpan.Zero)
        {
          return false;
        }

        Thread.Sleep(remaining < GraphPollInterval ? remaining : GraphPollInterval);
      }
    }

    /// <summary> Get topic names and type names currently visible in this node's local ROS graph cache. </summary>
    /// <see cref="INode.GetTopicNamesAndTypes"/>
    public IReadOnlyList<TopicNamesAndTypes> GetTopicNamesAndTypes(bool noDemangle = false)
    {
      IntPtr result = IntPtr.Zero;
      lock (mutex)
      {
        try
        {
          ThrowIfNodeNotUsable("query topic names and types");
          Utils.CheckReturnEnum(NativeRclInterface.rclcs_get_topic_names_and_types(
            ref nodeHandle,
            noDemangle,
            out result));
          return MarshalTopicNamesAndTypes(result);
        }
        finally
        {
          NativeRclInterface.rclcs_dispose_topic_names_and_types(result);
        }
      }
    }

    /// <summary>Copy flattened native graph data into managed immutable snapshots.</summary>
    private static IReadOnlyList<TopicNamesAndTypes> MarshalTopicNamesAndTypes(IntPtr result)
    {
      if (result == IntPtr.Zero)
      {
        return new List<TopicNamesAndTypes>().AsReadOnly();
      }

      rclcs_topic_names_and_types_t nativeResult =
        Marshal.PtrToStructure<rclcs_topic_names_and_types_t>(result);
      // Native flattened result uses size_t; checked keeps impossible-but-valid ABI values explicit.
      int topicCount = checked((int)nativeResult.size.ToUInt64());
      List<TopicNamesAndTypes> topics = new List<TopicNamesAndTypes>(topicCount);
      int typeArraySize = Marshal.SizeOf<rclcs_string_array_t>();

      for (int i = 0; i < topicCount; i++)
      {
        IntPtr namePtr = Marshal.ReadIntPtr(nativeResult.names, i * IntPtr.Size);
        string topicName = Marshal.PtrToStringAnsi(namePtr) ?? String.Empty;

        IntPtr typeArrayPtr = IntPtr.Add(nativeResult.types, i * typeArraySize);
        rclcs_string_array_t nativeTypes =
          Marshal.PtrToStructure<rclcs_string_array_t>(typeArrayPtr);
        // Native flattened result uses size_t; checked avoids silent truncation on 64-bit targets.
        int typeCount = checked((int)nativeTypes.size.ToUInt64());
        string[] types = new string[typeCount];
        for (int j = 0; j < typeCount; j++)
        {
          IntPtr typePtr = Marshal.ReadIntPtr(nativeTypes.data, j * IntPtr.Size);
          types[j] = Marshal.PtrToStringAnsi(typePtr) ?? String.Empty;
        }

        topics.Add(new TopicNamesAndTypes(topicName, Array.AsReadOnly(types)));
      }

      return topics.AsReadOnly();
    }
  }
}
