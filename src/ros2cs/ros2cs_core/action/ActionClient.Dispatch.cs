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
  public partial class ActionClient<TAction, TGoal, TResult, TFeedback>
  {
    public Task<ClientGoalHandle<TAction, TGoal, TResult, TFeedback>> SendGoalAsync(
      TGoal goal,
      Action<TFeedback> feedbackCallback = null,
      ActionUuid? goalId = null)
    {
      if (goal == null)
      {
        throw new ArgumentNullException(nameof(goal));
      }
      ActionUuid id = goalId ?? ActionUuid.NewRandom();
      byte[] rawId = id.ToBytes();
      var tcs = new TaskCompletionSource<ClientGoalHandle<TAction, TGoal, TResult, TFeedback>>(
        TaskCreationOptions.RunContinuationsAsynchronously);

      using (Message req = actionDef.CreateSendGoalRequest())
      {
        actionDef.WriteSendGoalRequest(req, rawId, goal);
        var internals = (MessageInternals)req;
        internals.WriteNativeMessage();

        lock (mutex)
        {
          ThrowIfDisposedLocked();
          int ret = NativeRclActions.rcl_action_send_goal_request(ref clientHandle, internals.Handle, out long seq);
          if (ret != RclActionRet.Ok)
          {
            Utils.CheckReturnEnum(ret);
          }
          pendingGoals[seq] = new PendingGoalRequest
          {
            GoalId = id,
            FeedbackCallback = feedbackCallback,
            Completion = tcs
          };
        }
      }
      return tcs.Task;
    }

    internal Task<ActionResultResponse<TResult>> SendGetResultAsync(ActionUuid goalId)
    {
      var tcs = new TaskCompletionSource<ActionResultResponse<TResult>>(
        TaskCreationOptions.RunContinuationsAsynchronously);
      using (Message req = actionDef.CreateGetResultRequest())
      {
        actionDef.WriteGetResultRequest(req, goalId.ToBytes());
        var internals = (MessageInternals)req;
        internals.WriteNativeMessage();

        lock (mutex)
        {
          ThrowIfDisposedLocked();
          int ret = NativeRclActions.rcl_action_send_result_request(ref clientHandle, internals.Handle, out long seq);
          if (ret != RclActionRet.Ok)
          {
            Utils.CheckReturnEnum(ret);
          }
          pendingResults[seq] = new PendingResultRequest { GoalId = goalId, Completion = tcs };
        }
      }
      return tcs.Task;
    }

    public Task<ActionCancelResult> CancelGoalAsync(ActionUuid goalId, int stampSec = 0, uint stampNanosec = 0)
    {
      var tcs = new TaskCompletionSource<ActionCancelResult>(TaskCreationOptions.RunContinuationsAsynchronously);
      byte[] rawId = goalId.ToBytes();
      lock (mutex)
      {
        ThrowIfDisposedLocked();
        int ret = NativeRclActions.rclcs_action_send_cancel_request(
          ref clientHandle, rawId, stampSec, stampNanosec, out long seq);
        if (ret != RclActionRet.Ok)
        {
          Utils.CheckReturnEnum(ret);
        }
        pendingCancels[seq] = tcs;
      }
      return tcs.Task;
    }

    public Task<ActionCancelResult> CancelAllGoalsAsync()
    {
      return CancelGoalAsync(ActionUuid.Zero, 0, 0);
    }

    bool IActionClientSpinTarget.TryGetWaitSetCounts(out ActionWaitSetCounts counts)
    {
      lock (mutex)
      {
        if (disposed)
        {
          counts = default(ActionWaitSetCounts);
          return false;
        }
        int ret = NativeRclActions.rcl_action_client_wait_set_get_num_entities(
          ref clientHandle, out UIntPtr sub, out UIntPtr guard, out UIntPtr timer, out UIntPtr cli, out UIntPtr srv);
        Utils.CheckReturnEnum(ret);
        counts = new ActionWaitSetCounts
        {
          Subscriptions = sub.ToUInt64(),
          GuardConditions = guard.ToUInt64(),
          Timers = timer.ToUInt64(),
          Clients = cli.ToUInt64(),
          Services = srv.ToUInt64()
        };
        return true;
      }
    }

    void IActionClientSpinTarget.ProcessReadyEvents(ActionClientReadyState ready)
    {
      if (ready.GoalResponseReady) { TakeGoalResponses(); }
      // Drain feedback before terminal status or result responses retire the goal's callback.
      if (ready.FeedbackReady) { TakeFeedbacks(); }
      if (ready.StatusReady) { TakeStatuses(); }
      if (ready.CancelResponseReady) { TakeCancelResponses(); }
      if (ready.ResultResponseReady) { TakeResultResponses(); }
    }

    void IActionClientSpinTarget.TakePendingEvents()
    {
      TakeGoalResponses();
      TakeFeedbacks();
      TakeStatuses();
      TakeCancelResponses();
      TakeResultResponses();
    }

    private void TakeGoalResponses()
    {
      for (int i = 0; i < MaxEventsPerDirectDrain; i++)
      {
        PendingGoalRequest pending = null;
        ClientGoalHandle<TAction, TGoal, TResult, TFeedback> handle = null;
        using (Message resp = actionDef.CreateSendGoalResponse())
        {
          var internals = (MessageInternals)resp;
          var header = default(rcl_rmw_request_id_t);
          int ret;
          lock (mutex)
          {
            if (disposed) { return; }
            ret = NativeRclActions.rcl_action_take_goal_response(ref clientHandle, ref header, internals.Handle);
            if (ret == RclActionRet.ClientTakeFailed) { return; }
            if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
            internals.ReadNativeMessage();
            if (!pendingGoals.TryGetValue(header.sequence_number, out pending)) { continue; }
            pendingGoals.Remove(header.sequence_number);
            actionDef.ReadSendGoalResponse(resp, out bool accepted, out int sec, out uint nanosec);
            handle = new ClientGoalHandle<TAction, TGoal, TResult, TFeedback>(this, pending.GoalId, accepted, sec, nanosec);
            if (accepted)
            {
              trackedGoals[pending.GoalId] = new TrackedGoal { Handle = handle, FeedbackCallback = pending.FeedbackCallback };
            }
          }
        }
        pending.Completion.TrySetResult(handle);
      }
    }

    private void TakeStatuses()
    {
      byte[] idBuf = new byte[MaxStatusEntries * 16];
      sbyte[] stBuf = new sbyte[MaxStatusEntries];
      for (int n = 0; n < MaxEventsPerDirectDrain; n++)
      {
        lock (mutex)
        {
          if (disposed) { return; }
          int ret = NativeRclActions.rclcs_action_take_status(
            ref clientHandle, idBuf, stBuf, (UIntPtr)MaxStatusEntries, out UIntPtr total);
          if (ret == RclActionRet.ClientTakeFailed) { return; }
          if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
          int count = Math.Min((int)total.ToUInt64(), MaxStatusEntries);
          for (int i = 0; i < count; i++)
          {
            ActionUuid id = ActionUuid.FromBytesAt(idBuf, i * 16);
            if (trackedGoals.TryGetValue(id, out TrackedGoal tracked))
            {
              var status = (ActionGoalStatus)stBuf[i];
              tracked.Handle.SetStatus(status);
              if (status == ActionGoalStatus.Succeeded || status == ActionGoalStatus.Canceled || status == ActionGoalStatus.Aborted)
              {
                // Drop terminal goals immediately so long-running clients do not accumulate entries.
                tracked.FeedbackCallback = null;
                trackedGoals.Remove(id);
              }
            }
          }
        }
      }
    }

    private void TakeFeedbacks()
    {
      for (int i = 0; i < MaxEventsPerDirectDrain; i++)
      {
        Action<TFeedback> cb = null;
        TFeedback fb = default(TFeedback);
        using (Message msg = actionDef.CreateFeedbackMessage())
        {
          var internals = (MessageInternals)msg;
          lock (mutex)
          {
            if (disposed) { return; }
            int ret = NativeRclActions.rcl_action_take_feedback(ref clientHandle, internals.Handle);
            if (ret == RclActionRet.ClientTakeFailed) { return; }
            if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
            internals.ReadNativeMessage();
            actionDef.ReadFeedbackMessage(msg, out byte[] rawId, out fb);
            ActionUuid id = ActionUuid.FromBytes(rawId);
            if (trackedGoals.TryGetValue(id, out TrackedGoal tracked))
            {
              cb = tracked.FeedbackCallback;
            }
          }
        }
        if (cb != null)
        {
          try { cb(fb); }
          catch (Exception e) { Ros2csLogger.GetInstance().LogError("ActionClient feedback callback error: " + e); }
        }
      }
    }

    private void TakeCancelResponses()
    {
      byte[] idBuf = new byte[MaxCancelEntries * 16];
      for (int n = 0; n < MaxEventsPerDirectDrain; n++)
      {
        TaskCompletionSource<ActionCancelResult> tcs = null;
        ActionCancelResult result = null;
        var header = default(rcl_rmw_request_id_t);
        lock (mutex)
        {
          if (disposed) { return; }
          int ret = NativeRclActions.rclcs_action_take_cancel_response(
            ref clientHandle, ref header, out sbyte returnCode, idBuf, (UIntPtr)MaxCancelEntries, out UIntPtr total);
          if (ret == RclActionRet.ClientTakeFailed) { return; }
          if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
          if (!pendingCancels.TryGetValue(header.sequence_number, out tcs)) { continue; }
          pendingCancels.Remove(header.sequence_number);
          int count = Math.Min((int)total.ToUInt64(), MaxCancelEntries);
          var ids = new List<ActionUuid>(count);
          for (int i = 0; i < count; i++)
          {
            ids.Add(ActionUuid.FromBytesAt(idBuf, i * 16));
          }
          result = new ActionCancelResult((ActionCancelErrorCode)returnCode, ids);
        }
        tcs.TrySetResult(result);
      }
    }

    private void TakeResultResponses()
    {
      for (int i = 0; i < MaxEventsPerDirectDrain; i++)
      {
        PendingResultRequest pending = null;
        ActionResultResponse<TResult> result = null;
        using (Message resp = actionDef.CreateGetResultResponse())
        {
          var internals = (MessageInternals)resp;
          var header = default(rcl_rmw_request_id_t);
          lock (mutex)
          {
            if (disposed) { return; }
            int ret = NativeRclActions.rcl_action_take_result_response(ref clientHandle, ref header, internals.Handle);
            if (ret == RclActionRet.ClientTakeFailed) { return; }
            if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
            internals.ReadNativeMessage();
            if (!pendingResults.TryGetValue(header.sequence_number, out pending)) { continue; }
            pendingResults.Remove(header.sequence_number);
            actionDef.ReadGetResultResponse(resp, out sbyte status, out TResult payload);
            var goalStatus = (ActionGoalStatus)status;
            if (trackedGoals.TryGetValue(pending.GoalId, out TrackedGoal tracked))
            {
              tracked.Handle.SetStatus(goalStatus);
              tracked.FeedbackCallback = null;
              trackedGoals.Remove(pending.GoalId);
            }
            result = new ActionResultResponse<TResult>(goalStatus, payload);
          }
        }
        pending.Completion.TrySetResult(result);
      }
    }

    private void ThrowIfDisposedLocked()
    {
      if (disposed || node.IsDisposed || !Ros2cs.Ok())
      {
        throw new ObjectDisposedException(nameof(ActionClient<TAction, TGoal, TResult, TFeedback>));
      }
    }
  }
}
