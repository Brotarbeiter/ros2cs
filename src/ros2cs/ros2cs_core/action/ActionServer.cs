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
using ROS2.Internal;

namespace ROS2
{
  /// <summary>Represents an accepted goal on an <see cref="ActionServer{TAction, TGoal, TResult, TFeedback}"/>.</summary>
  public sealed class ServerGoalHandle<TAction, TGoal, TResult, TFeedback>
    where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
    where TGoal : Message, new()
    where TResult : Message, new()
    where TFeedback : Message, new()
  {
    private readonly ActionServer<TAction, TGoal, TResult, TFeedback> server;
    internal IntPtr NativeHandle;
    internal ActionGoalStatus CachedStatus;
    // Owns the serialized GetResult_Response snapshot so callers may dispose their TResult immediately.
    internal Message TerminalResultResponse;
    internal readonly List<rcl_rmw_request_id_t> ResultWaiters = new List<rcl_rmw_request_id_t>();
    private volatile bool cancelRequested;

    internal ServerGoalHandle(
      ActionServer<TAction, TGoal, TResult, TFeedback> server,
      ActionUuid goalId,
      TGoal goal,
      IntPtr nativeHandle,
      int stampSec,
      uint stampNanosec)
    {
      this.server = server;
      GoalId = goalId;
      Goal = goal;
      NativeHandle = nativeHandle;
      StampSec = stampSec;
      StampNanosec = stampNanosec;
      CachedStatus = ActionGoalStatus.Accepted;
    }

    public ActionUuid GoalId { get; }
    public TGoal Goal { get; }
    public int StampSec { get; }
    public uint StampNanosec { get; }
    public bool IsCancelRequested { get { return cancelRequested; } }
    public ActionGoalStatus Status { get { lock (server.Mutex) { return CachedStatus; } } }
    public bool IsActive
    {
      get
      {
        lock (server.Mutex)
        {
          return !server.IsDisposedLocked
            && NativeHandle != IntPtr.Zero
            && (CachedStatus == ActionGoalStatus.Accepted
              || CachedStatus == ActionGoalStatus.Executing
              || CachedStatus == ActionGoalStatus.Canceling);
        }
      }
    }

    internal void MarkCancelRequested()
    {
      cancelRequested = true;
    }

    internal void DisposeTerminalResult()
    {
      if (TerminalResultResponse != null)
      {
        TerminalResultResponse.Dispose();
        TerminalResultResponse = null;
      }
    }

    public void PublishFeedback(TFeedback feedback)
    {
      if (feedback == null)
      {
        throw new ArgumentNullException(nameof(feedback));
      }
      server.PublishFeedback(this, feedback);
    }

    public void Succeed(TResult result) => server.FinishGoal(this, RclActionGoalEvent.Succeed, ActionGoalStatus.Succeeded, result);
    public void Abort(TResult result) => server.FinishGoal(this, RclActionGoalEvent.Abort, ActionGoalStatus.Aborted, result);
    public void Canceled(TResult result) => server.FinishGoal(this, RclActionGoalEvent.Canceled, ActionGoalStatus.Canceled, result);
  }

  /// <summary>Node-owned ROS 2 action server built on <c>rcl_action</c>.</summary>
  public partial class ActionServer<TAction, TGoal, TResult, TFeedback>
    : IActionServerSpinTarget, INodeChildEntity
    where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
    where TGoal : Message, new()
    where TResult : Message, new()
    where TFeedback : Message, new()
  {
    // Keep wide headroom below Int64.MaxValue because rcl_timer computes (now + period)
    // using signed 64-bit Unix-epoch nanoseconds (~1.8e18 in 2027), so long.MaxValue overflows.
    private const long MaxSafeResultTimeoutNanoseconds = 36500L * 24L * 3600L * 1000000000L;
    private const long DefaultResultTimeoutNanoseconds = 900L * 1000000000L;
    private const int MaxGoalsPerBatch = 64;
    private const int MaxEventsPerDirectDrain = 32;

    private readonly TAction actionDef;
    private readonly Node node;
    private readonly Func<ActionUuid, TGoal, ActionGoalResponse> goalCallback;
    private readonly Action<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>> executeCallback;
    private readonly Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, Task> executeAsyncCallback;
    private readonly Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, ActionCancelResponse> cancelCallback;
    private readonly bool neverExpireResults;
    private readonly object mutex = new object();
    private readonly Dictionary<ActionUuid, ServerGoalHandle<TAction, TGoal, TResult, TFeedback>> goals =
      new Dictionary<ActionUuid, ServerGoalHandle<TAction, TGoal, TResult, TFeedback>>();
    private rcl_action_server_t serverHandle;
    private IntPtr serverOptions = IntPtr.Zero;
    private IntPtr clockHandle = IntPtr.Zero;
    private volatile bool disposed;

    public string ActionName { get; }
    public object Mutex { get { return mutex; } }
    public rcl_action_server_t Handle { get { return serverHandle; } }
    public bool IsDisposed { get { return disposed; } }
    internal bool IsDisposedLocked { get { return disposed; } }

    internal ActionServer(
      string actionName,
      Node node,
      Func<ActionUuid, TGoal, ActionGoalResponse> goalCallback,
      Action<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>> executeCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, Task> executeAsyncCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, ActionCancelResponse> cancelCallback,
      TimeSpan? resultTimeout,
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
      if (executeCallback == null && executeAsyncCallback == null)
      {
        disposed = true;
        GC.SuppressFinalize(this);
        throw new ArgumentNullException(nameof(executeCallback), "An execute callback must be provided.");
      }
      ActionName = actionName;
      this.node = node;
      this.goalCallback = goalCallback;
      this.executeCallback = executeCallback;
      this.executeAsyncCallback = executeAsyncCallback;
      this.cancelCallback = cancelCallback;

      neverExpireResults = resultTimeout.HasValue && resultTimeout.Value < TimeSpan.Zero;
      long timeoutNs = ConvertResultTimeoutToNanoseconds(resultTimeout);
      try
      {
        actionDef = new TAction();
        rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
        clockHandle = NativeRclInterface.rclcs_ros_clock_create(ref allocator);
        if (clockHandle == IntPtr.Zero)
        {
          throw new RuntimeError("Failed to create ROS clock for action server: " + Utils.PopRclErrorString());
        }
        using (var g = new OptionalQosScope(goalServiceQos))
        using (var r = new OptionalQosScope(resultServiceQos))
        using (var c = new OptionalQosScope(cancelServiceQos))
        using (var f = new OptionalQosScope(feedbackTopicQos))
        using (var s = new OptionalQosScope(statusTopicQos))
        {
          serverOptions = NativeRclActions.rclcs_action_server_create_options(
            g.Handle, r.Handle, c.Handle, f.Handle, s.Handle, timeoutNs);
          if (serverOptions == IntPtr.Zero)
          {
            throw new RuntimeError("Failed to create action server options.");
          }
        }
        serverHandle = NativeRclActions.rcl_action_get_zero_initialized_server();
        int ret = NativeRclActions.rcl_action_server_init(
          ref serverHandle, ref node.nodeHandle, clockHandle, actionDef.ActionTypeSupportHandle, actionName, serverOptions);
        Utils.CheckReturnEnum(ret);
      }
      catch
      {
        disposed = true;
        GC.SuppressFinalize(this);
        DisposeNativeSupportLocked();
        throw;
      }
    }

    private static long ConvertResultTimeoutToNanoseconds(TimeSpan? resultTimeout)
    {
      if (!resultTimeout.HasValue)
      {
        return DefaultResultTimeoutNanoseconds;
      }
      TimeSpan value = resultTimeout.Value;
      // rcl_action_server_init passes result_timeout into rcl_timer_init, which rejects negative
      // durations, and rcl_timer_reset computes (now + period), which overflows for long.MaxValue.
      // Negative timeouts map to a 100-year safe period and ActionServer skips ExpireGoals.
      if (value < TimeSpan.Zero)
      {
        return MaxSafeResultTimeoutNanoseconds;
      }
      const long NanosecondsPerTick = 100L;
      const long MaxTicks = MaxSafeResultTimeoutNanoseconds / NanosecondsPerTick;
      return value.Ticks >= MaxTicks ? MaxSafeResultTimeoutNanoseconds : value.Ticks * NanosecondsPerTick;
    }

    ~ActionServer()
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
        if (node != null) { node.RemoveActionServer(this); }
        return;
      }

      lock (mutex)
      {
        if (disposed)
        {
          return;
        }
        disposed = true;
        // rcl_action_server owns internal rcl_action_goal_handle_t allocations; clear managed refs only.
        foreach (var goal in goals.Values)
        {
          goal.NativeHandle = IntPtr.Zero;
          goal.DisposeTerminalResult();
          goal.ResultWaiters.Clear();
        }
        goals.Clear();

        if (node != null && !node.IsDisposed)
        {
          int ret = NativeRclActions.rcl_action_server_fini(ref serverHandle, ref node.nodeHandle);
          if (disposing && ret != RclActionRet.Ok)
          {
            try { Utils.CheckReturnEnum(ret); }
            finally { DisposeNativeSupportLocked(); }
          }
        }
        DisposeNativeSupportLocked();
      }
    }

    private void DisposeNativeSupportLocked()
    {
      if (serverOptions != IntPtr.Zero)
      {
        NativeRclActions.rclcs_action_server_dispose_options(serverOptions);
        serverOptions = IntPtr.Zero;
      }
      if (clockHandle != IntPtr.Zero)
      {
        NativeRclInterface.rclcs_ros_clock_dispose(clockHandle);
        clockHandle = IntPtr.Zero;
      }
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
