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
// - Pruned directly disposed nodes before enforcing name uniqueness.
// - Added opt-in node options and TryRemoveNode release outcomes.
// - Logged node creation results only after registration and outside the global lock.
// - Split Ros2cs node management into runtime/Ros2cs.Nodes.cs.

using System;

namespace ROS2
{
  public static partial class Ros2cs
  {
    /// <summary> Create a ros2 (rcl) node using default node options. </summary>
    /// <remarks> Creates a node in the global context and adds it to an internal collection.
    /// Checks for name uniqueness. Throws if name is not unique or Ok() is not true. </remarks>
    /// <param name="nodeName"> A valid node name, which will be first checked for uniqueness,
    /// then validated inside rcl according to naming rules (will throw exception if invalid). </param>
    /// <returns>
    /// The registered node. A concurrent <see cref="Shutdown"/> or a logging callback that
    /// calls <see cref="Shutdown"/> can dispose the node before this method returns.
    /// </returns>
    public static INode CreateNode(string nodeName)
    {
      return CreateNodeCore(nodeName, NodeOptions.Default);
    }

    /// <summary> Create a ros2 (rcl) node using explicit node options. </summary>
    /// <remarks> Creates a node in the global context and adds it to an internal collection.
    /// Checks for name uniqueness. Throws if name is not unique or Ok() is not true. </remarks>
    /// <param name="nodeName"> A valid node name, which will be first checked for uniqueness,
    /// then validated inside rcl according to naming rules (will throw exception if invalid). </param>
    /// <param name="options"> Options applied to native node defaults before creation. </param>
    /// <returns>
    /// The registered node. A concurrent <see cref="Shutdown"/> or a logging callback that
    /// calls <see cref="Shutdown"/> can dispose the node before this method returns.
    /// </returns>
    public static INode CreateNode(string nodeName, NodeOptions options)
    {
      if (options == null)
      {
        throw new ArgumentNullException(nameof(options));
      }

      return CreateNodeCore(nodeName, options);
    }

    /// <summary>Shared node creation path for default and explicit node options.</summary>
    private static INode CreateNodeCore(string nodeName, NodeOptions options)
    {
      Node new_node = null;
      lock (mutex)
      {
        if (Ok())
        {
          nodes.RemoveAll(node => node.IsDisposed);
          foreach (var node in nodes)
          {
            if (node.Name == nodeName)
            {
              throw new InvalidOperationException("Node with name " + nodeName + " already exists, cannot create");
            }
          }

          new_node = new Node(nodeName, ref global_context, options);
          nodes.Add(new_node);
        }
      }

      // Log only after the node is registered and the global lock is released: an application
      // log callback may call Shutdown, which must see and finalize this node.
      if (new_node == null)
      {
        Ros2csLogger.GetInstance().LogError("Ros2cs is not initialized, cannot create node");
        throw new NotInitializedException();
      }
      Ros2csLogger.GetInstance().LogInfo("Node initialized");
      return new_node;
    }

    /// <summary> Remove and dispose ros2 (rcl) node </summary>
    /// <remarks> You can call Shutdown to dispose all the nodes, this is only needed when
    /// node needs to be removed while others are still meant to be running </remarks>
    /// <param name="node"> a node to remove as returned by previous CreateNode call </param>
    /// <returns> Whether the node was in the internal collection, which should always be true
    /// unless this is called more than once for a node (which is ok). Return value can be
    /// safely ignored. It is not a native release outcome; use <see cref="TryRemoveNode"/>
    /// for that. Native cleanup errors are thrown only by the call that ran the cleanup. </returns>
    public static bool RemoveNode(INode node)
    {
      lock (mutex)
      {
        if (!initialized)
        {
          return false; // removal is handled with shutdown already
        }

        Node rosNode = node as Node;
        if (rosNode == null)
        {
          try
          {
            node.Dispose();
          }
          finally
          {
            nodes.Remove(node);
          }
          return true;
        }

        // Node release is never retried, so the node leaves the collection whatever the outcome.
        rosNode.ReleaseExplicitly(true, out AggregateException error, out bool performed);
        nodes.Remove(node);
        if (performed && error != null)
        {
          throw error;
        }
        return true;
      }
    }

    /// <summary> Remove and dispose a node created by CreateNode, reporting the native outcome. </summary>
    /// <remarks> Works in every runtime state. A node already released by Shutdown or Dispose
    /// reports the outcome recorded then: <see cref="NativeReleaseResult.AlreadyReleased"/> after
    /// success, or <see cref="NativeReleaseResult.TerminalFailure"/> again after a failed release.
    /// See <see cref="Node.TryDispose"/> for the node release contract. </remarks>
    /// <param name="node"> a node returned by CreateNode </param>
    /// <param name="error"> Errors from the native cleanup that produced the result, or null. </param>
    public static NativeReleaseResult TryRemoveNode(INode node, out Exception error)
    {
      if (node == null)
      {
        throw new ArgumentNullException(nameof(node));
      }
      Node rosNode = node as Node;
      if (rosNode == null)
      {
        throw new ArgumentException("Only nodes created by Ros2cs.CreateNode can be removed.", nameof(node));
      }

      lock (mutex)
      {
        NativeReleaseResult result = rosNode.ReleaseExplicitly(true, out AggregateException releaseError, out _);
        if (result != NativeReleaseResult.RetryableFailure)
        {
          nodes.Remove(node);
        }
        error = releaseError;
        return result;
      }
    }
  }
}
