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
using System.Collections.Generic;
using System.Threading.Tasks;

namespace ROS2
{
  public partial class Node : IActionNode
  {
    private HashSet<IActionClientBase> actionClients;
    private HashSet<IActionServerBase> actionServers;

    private void InitActionCollections()
    {
      actionClients = new HashSet<IActionClientBase>();
      actionServers = new HashSet<IActionServerBase>();
    }

    private bool DisposeActionChildren(bool disposing, ref List<Exception> exceptions)
    {
      bool failed = false;
      if (actionClients != null)
      {
        failed |= DisposeChildren(actionClients, disposing, ref exceptions);
        actionClients.Clear();
      }
      if (actionServers != null)
      {
        failed |= DisposeChildren(actionServers, disposing, ref exceptions);
        actionServers.Clear();
      }
      return failed;
    }

    internal void AppendActionEntities(
      ref IActionClientSpinTarget[] targetClients,
      ref int clientCount,
      ref IActionServerSpinTarget[] targetServers,
      ref int serverCount)
    {
      lock (mutex)
      {
        if (actionClients != null)
        {
          foreach (IActionClientBase client in actionClients)
          {
            if (!client.IsDisposed && client is IActionClientSpinTarget target)
            {
              if (targetClients == null) { targetClients = new IActionClientSpinTarget[4]; }
              else if (clientCount == targetClients.Length) { Array.Resize(ref targetClients, targetClients.Length * 2); }
              targetClients[clientCount++] = target;
            }
          }
        }
        if (actionServers != null)
        {
          foreach (IActionServerBase server in actionServers)
          {
            if (!server.IsDisposed && server is IActionServerSpinTarget target)
            {
              if (targetServers == null) { targetServers = new IActionServerSpinTarget[4]; }
              else if (serverCount == targetServers.Length) { Array.Resize(ref targetServers, targetServers.Length * 2); }
              targetServers[serverCount++] = target;
            }
          }
        }
      }
    }

    /// <inheritdoc/>
    public ActionClient<TAction, TGoal, TResult, TFeedback> CreateActionClient<TAction, TGoal, TResult, TFeedback>(
      string actionName,
      QualityOfServiceProfile goalServiceQos = null,
      QualityOfServiceProfile resultServiceQos = null,
      QualityOfServiceProfile cancelServiceQos = null,
      QualityOfServiceProfile feedbackTopicQos = null,
      QualityOfServiceProfile statusTopicQos = null)
      where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
      where TGoal : Message, new()
      where TResult : Message, new()
      where TFeedback : Message, new()
    {
      ActionClient<TAction, TGoal, TResult, TFeedback> client;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create action client");
        client = new ActionClient<TAction, TGoal, TResult, TFeedback>(
          actionName, this, goalServiceQos, resultServiceQos, cancelServiceQos, feedbackTopicQos, statusTopicQos);
        actionClients.Add(client);
      }
      logger.LogInfo("Created action client for " + actionName);
      return client;
    }

    /// <inheritdoc/>
    public ActionServer<TAction, TGoal, TResult, TFeedback> CreateActionServer<TAction, TGoal, TResult, TFeedback>(
      string actionName,
      Func<ActionUuid, TGoal, ActionGoalResponse> goalCallback,
      Action<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>> executeCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, ActionCancelResponse> cancelCallback = null,
      TimeSpan? resultTimeout = null,
      QualityOfServiceProfile goalServiceQos = null,
      QualityOfServiceProfile resultServiceQos = null,
      QualityOfServiceProfile cancelServiceQos = null,
      QualityOfServiceProfile feedbackTopicQos = null,
      QualityOfServiceProfile statusTopicQos = null)
      where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
      where TGoal : Message, new()
      where TResult : Message, new()
      where TFeedback : Message, new()
    {
      ActionServer<TAction, TGoal, TResult, TFeedback> server;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create action server");
        server = new ActionServer<TAction, TGoal, TResult, TFeedback>(
          actionName, this, goalCallback, executeCallback, null, cancelCallback, resultTimeout,
          goalServiceQos, resultServiceQos, cancelServiceQos, feedbackTopicQos, statusTopicQos);
        actionServers.Add(server);
      }
      logger.LogInfo("Created action server for " + actionName);
      return server;
    }

    /// <inheritdoc/>
    public ActionServer<TAction, TGoal, TResult, TFeedback> CreateActionServer<TAction, TGoal, TResult, TFeedback>(
      string actionName,
      Func<ActionUuid, TGoal, ActionGoalResponse> goalCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, Task> executeCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, ActionCancelResponse> cancelCallback = null,
      TimeSpan? resultTimeout = null,
      QualityOfServiceProfile goalServiceQos = null,
      QualityOfServiceProfile resultServiceQos = null,
      QualityOfServiceProfile cancelServiceQos = null,
      QualityOfServiceProfile feedbackTopicQos = null,
      QualityOfServiceProfile statusTopicQos = null)
      where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
      where TGoal : Message, new()
      where TResult : Message, new()
      where TFeedback : Message, new()
    {
      ActionServer<TAction, TGoal, TResult, TFeedback> server;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create action server");
        server = new ActionServer<TAction, TGoal, TResult, TFeedback>(
          actionName, this, goalCallback, null, executeCallback, cancelCallback, resultTimeout,
          goalServiceQos, resultServiceQos, cancelServiceQos, feedbackTopicQos, statusTopicQos);
        actionServers.Add(server);
      }
      logger.LogInfo("Created action server for " + actionName);
      return server;
    }

    /// <inheritdoc/>
    public bool RemoveActionClient(IActionClientBase actionClient)
    {
      string actionName = null;
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (actionClients == null || !actionClients.Contains(actionClient))
          {
            return false;
          }
          actionName = actionClient.ActionName;
          try { ((INodeChildEntity)actionClient).DisposeFromNode(true); }
          finally { actionClients.Remove(actionClient); }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }
      logger.LogInfo("Removing action client for " + actionName);
      return true;
    }

    /// <inheritdoc/>
    public bool RemoveActionServer(IActionServerBase actionServer)
    {
      string actionName = null;
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (actionServers == null || !actionServers.Contains(actionServer))
          {
            return false;
          }
          actionName = actionServer.ActionName;
          try { ((INodeChildEntity)actionServer).DisposeFromNode(true); }
          finally { actionServers.Remove(actionServer); }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }
      logger.LogInfo("Removing action server for " + actionName);
      return true;
    }
  }
}
