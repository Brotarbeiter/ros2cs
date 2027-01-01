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
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using ROS2.Internal;

namespace ROS2
{
  /// <summary>Represents a goal tracked by an <see cref="ActionClient{TAction, TGoal, TResult, TFeedback}"/>.</summary>
  public sealed class ClientGoalHandle<TAction, TGoal, TResult, TFeedback>
    where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
    where TGoal : Message, new()
    where TResult : Message, new()
    where TFeedback : Message, new()
  {
    private readonly ActionClient<TAction, TGoal, TResult, TFeedback> owner;
    private readonly object resultLock = new object();
    private Task<ActionResultResponse<TResult>> resultTask;
    private volatile int status;

    internal ClientGoalHandle(
      ActionClient<TAction, TGoal, TResult, TFeedback> owner,
      ActionUuid goalId,
      bool accepted,
      int stampSec,
      uint stampNanosec)
    {
      this.owner = owner;
      GoalId = goalId;
      Accepted = accepted;
      StampSec = stampSec;
      StampNanosec = stampNanosec;
      status = accepted ? (int)ActionGoalStatus.Accepted : (int)ActionGoalStatus.Unknown;
    }

    public ActionUuid GoalId { get; }
    public bool Accepted { get; }
    public int StampSec { get; }
    public uint StampNanosec { get; }
    public ActionGoalStatus Status { get { return (ActionGoalStatus)status; } }

    internal void SetStatus(ActionGoalStatus newStatus)
    {
      status = (int)newStatus;
    }

    public Task<ActionResultResponse<TResult>> GetResultAsync()
    {
      if (!Accepted)
      {
        throw new InvalidOperationException("Cannot request a result for a rejected action goal.");
      }
      lock (resultLock)
      {
        if (resultTask == null)
        {
          resultTask = owner.SendGetResultAsync(GoalId);
        }
        return resultTask;
      }
    }

    public Task<ActionCancelResult> CancelGoalAsync()
    {
      if (!Accepted)
      {
        throw new InvalidOperationException("Cannot cancel a rejected action goal.");
      }
      return owner.CancelGoalAsync(GoalId);
    }
  }

  /// <summary>Node-owned ROS 2 action client built on <c>rcl_action</c>.</summary>
  public partial class ActionClient<TAction, TGoal, TResult, TFeedback>
    : IActionClientSpinTarget, INodeChildEntity
    where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
    where TGoal : Message, new()
    where TResult : Message, new()
    where TFeedback : Message, new()
  {
    private const int GraphPollIntervalMs = 50;
    private const int MaxEventsPerDirectDrain = 32;

    private sealed class PendingGoalRequest
    {
      internal ActionUuid GoalId;
      internal Action<TFeedback> FeedbackCallback;
      internal TaskCompletionSource<ClientGoalHandle<TAction, TGoal, TResult, TFeedback>> Completion;
      internal ActionGoalStatus? EarlyStatus;
    }

    private sealed class PendingResultRequest
    {
      internal ActionUuid GoalId;
      internal TaskCompletionSource<ActionResultResponse<TResult>> Completion;
    }

    private sealed class TrackedGoal
    {
      internal ClientGoalHandle<TAction, TGoal, TResult, TFeedback> Handle;
      internal Action<TFeedback> FeedbackCallback;
      internal bool TerminalPendingDrain;
      internal int TerminalDrainBatches;
    }

    private readonly TAction actionDef;
    private readonly Node node;
    private readonly object mutex = new object();
    private readonly Dictionary<long, PendingGoalRequest> pendingGoals = new Dictionary<long, PendingGoalRequest>();
    private readonly Dictionary<long, PendingResultRequest> pendingResults = new Dictionary<long, PendingResultRequest>();
    private readonly Dictionary<long, TaskCompletionSource<ActionCancelResult>> pendingCancels =
      new Dictionary<long, TaskCompletionSource<ActionCancelResult>>();
    private readonly Dictionary<ActionUuid, TrackedGoal> trackedGoals = new Dictionary<ActionUuid, TrackedGoal>();
    private rcl_action_client_t clientHandle;
    private IntPtr clientOptions = IntPtr.Zero;
    private volatile bool disposed;

    public string ActionName { get; }
    public object Mutex { get { return mutex; } }
    public rcl_action_client_t Handle { get { return clientHandle; } }
    public bool IsDisposed { get { return disposed; } }

    internal ActionClient(
      string actionName,
      Node node,
      QualityOfServiceProfile goalServiceQos,
      QualityOfServiceProfile resultServiceQos,
      QualityOfServiceProfile cancelServiceQos,
      QualityOfServiceProfile feedbackTopicQos,
      QualityOfServiceProfile statusTopicQos)
    {
      if (string.IsNullOrEmpty(actionName))
      {
        disposed = true;
        GC.SuppressFinalize(this);
        throw new ArgumentException("Action name must not be null or empty.", nameof(actionName));
      }
      ActionName = actionName;
      this.node = node;
      try
      {
        actionDef = new TAction();
        using (var g = new OptionalQosScope(goalServiceQos))
        using (var r = new OptionalQosScope(resultServiceQos))
        using (var c = new OptionalQosScope(cancelServiceQos))
        using (var f = new OptionalQosScope(feedbackTopicQos))
        using (var s = new OptionalQosScope(statusTopicQos))
        {
          clientOptions = NativeRclActions.rclcs_action_client_create_options(
            g.Handle, r.Handle, c.Handle, f.Handle, s.Handle);
          if (clientOptions == IntPtr.Zero)
          {
            throw new RuntimeError("Failed to create action client options.");
          }
        }
        clientHandle = NativeRclActions.rcl_action_get_zero_initialized_client();
        int ret = NativeRclActions.rcl_action_client_init(
          ref clientHandle, ref node.nodeHandle, actionDef.ActionTypeSupportHandle, actionName, clientOptions);
        Utils.CheckReturnEnum(ret);
      }
      catch
      {
        disposed = true;
        GC.SuppressFinalize(this);
        if (clientOptions != IntPtr.Zero)
        {
          NativeRclActions.rclcs_action_client_dispose_options(clientOptions);
          clientOptions = IntPtr.Zero;
        }
        throw;
      }
    }

    ~ActionClient()
    {
      Dispose(false, false);
    }

    public void Dispose()
    {
      Dispose(true, true);
      GC.SuppressFinalize(this);
    }

    void INodeChildEntity.DisposeFromNode(bool disposing)
    {
      Dispose(disposing, false);
      GC.SuppressFinalize(this);
    }

    private void Dispose(bool disposing, bool removeFromNode)
    {
      if (removeFromNode && !disposed)
      {
        if (node != null) { node.RemoveActionClient(this); }
        return;
      }

      List<Action> failCallbacks = null;
      lock (mutex)
      {
        if (disposed)
        {
          return;
        }
        disposed = true;
        failCallbacks = DrainPendingFailuresLocked();

        if (node != null && !node.IsDisposed)
        {
          int ret = NativeRclActions.rcl_action_client_fini(ref clientHandle, ref node.nodeHandle);
          if (disposing && ret != RclActionRet.Ok)
          {
            try { Utils.CheckReturnEnum(ret); }
            finally
            {
              DisposeOptionsLocked();
              InvokeAll(failCallbacks);
            }
          }
        }
        DisposeOptionsLocked();
      }
      InvokeAll(failCallbacks);
    }

    private void DisposeOptionsLocked()
    {
      if (clientOptions != IntPtr.Zero)
      {
        NativeRclActions.rclcs_action_client_dispose_options(clientOptions);
        clientOptions = IntPtr.Zero;
      }
    }

    private List<Action> DrainPendingFailuresLocked()
    {
      var actions = new List<Action>();
      var ex = new ObjectDisposedException(nameof(ActionClient<TAction, TGoal, TResult, TFeedback>));
      foreach (var item in pendingGoals.Values)
      {
        var tcs = item.Completion;
        actions.Add(() => tcs.TrySetException(ex));
      }
      pendingGoals.Clear();
      foreach (var item in pendingResults.Values)
      {
        var captured = item.Completion;
        actions.Add(() => captured.TrySetException(ex));
      }
      pendingResults.Clear();
      foreach (var tcs in pendingCancels.Values)
      {
        var captured = tcs;
        actions.Add(() => captured.TrySetException(ex));
      }
      pendingCancels.Clear();
      ClearPendingFeedbackStateLocked();
      trackedGoals.Clear();
      return actions;
    }

    private static void InvokeAll(List<Action> callbacks)
    {
      if (callbacks == null)
      {
        return;
      }
      foreach (var cb in callbacks)
      {
        try { cb(); }
        catch (Exception e) { Ros2csLogger.GetInstance().LogError("ActionClient callback error: " + e); }
      }
    }

    public bool IsActionServerAvailable()
    {
      lock (mutex)
      {
        if (disposed || node.IsDisposed || !Ros2cs.Ok())
        {
          return false;
        }
        int ret = NativeRclActions.rcl_action_server_is_available(ref node.nodeHandle, ref clientHandle, out bool available);
        return ret == RclActionRet.Ok && available;
      }
    }

    public bool WaitForActionServer(TimeSpan timeout)
    {
      var watch = Stopwatch.StartNew();
      while (watch.Elapsed < timeout)
      {
        if (IsActionServerAvailable())
        {
          return true;
        }
        if (disposed || node.IsDisposed || !Ros2cs.Ok())
        {
          return false;
        }
        Thread.Sleep(GraphPollIntervalMs);
      }
      return IsActionServerAvailable();
    }

    private sealed class OptionalQosScope : IDisposable
    {
      private readonly QosScope inner;
      internal OptionalQosScope(QualityOfServiceProfile qos)
      {
        inner = qos == null ? null : new QosScope(qos, QosPresetProfile.SERVICES_DEFAULT);
      }
      internal IntPtr Handle { get { return inner == null ? IntPtr.Zero : inner.Handle; } }
      public void Dispose() { inner?.Dispose(); }
    }
  }
}
