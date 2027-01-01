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
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using ROS2.Internal;

namespace ROS2
{
  public partial class ActionServer<TAction, TGoal, TResult, TFeedback>
  {
    private static void LogIfFailed(string operation, int ret)
    {
      if (ret == RclActionRet.Ok) { return; }
      string errorMessage = Utils.PopRclErrorString();
      if (errorMessage != null &&
          errorMessage.IndexOf("client will not receive response", StringComparison.Ordinal) >= 0)
      {
        return;
      }
      string suffix = string.IsNullOrEmpty(errorMessage) ? string.Empty : ": " + errorMessage;
      Ros2csLogger.GetInstance().LogError("ActionServer " + operation + " failed with rcl ret " + ret + suffix);
    }

    internal void PublishFeedback(ServerGoalHandle<TAction, TGoal, TResult, TFeedback> handle, TFeedback feedback)
    {
      using (Message msg = actionDef.CreateFeedbackMessage())
      {
        actionDef.WriteFeedbackMessage(msg, handle.GoalId.ToBytes(), feedback);
        var internals = (MessageInternals)msg;
        lock (mutex)
        {
          if (disposed || handle.NativeHandle == IntPtr.Zero)
          {
            return;
          }
          int ret = NativeRclActions.rcl_action_publish_feedback(ref serverHandle, internals.Handle);
          if (ret != RclActionRet.Ok)
          {
            Utils.CheckReturnEnum(ret);
          }
        }
      }
    }

    internal void FinishGoal(
      ServerGoalHandle<TAction, TGoal, TResult, TFeedback> handle,
      RclActionGoalEvent goalEvent,
      ActionGoalStatus targetStatus,
      TResult result)
    {
      Message responseEnvelope = actionDef.CreateGetResultResponse();
      bool stored = false;
      try
      {
        // Snapshot the result immediately so callers may dispose their TResult right after FinishGoal returns.
        actionDef.WriteGetResultResponse(responseEnvelope, (sbyte)targetStatus, result);
        var responseInternals = (MessageInternals)responseEnvelope;
        lock (mutex)
        {
          if (disposed || handle.NativeHandle == IntPtr.Zero)
          {
            return;
          }
          if (handle.CachedStatus == ActionGoalStatus.Succeeded
              || handle.CachedStatus == ActionGoalStatus.Aborted
              || handle.CachedStatus == ActionGoalStatus.Canceled)
          {
            return;
          }
          int ret = NativeRclActions.rcl_action_update_goal_state(handle.NativeHandle, (int)goalEvent);
          if (ret != RclActionRet.Ok)
          {
            Utils.CheckReturnEnum(ret);
          }
          handle.CachedStatus = targetStatus;
          handle.DisposeTerminalResult();
          handle.TerminalResultResponse = responseEnvelope;
          stored = true;
          // Record terminal time in rcl_action so resultTimeout and rcl_action_expire_goals arm properly.
          int notifyRet = NativeRclActions.rcl_action_notify_goal_done(ref serverHandle);
          if (notifyRet != RclActionRet.Ok)
          {
            Ros2csLogger.GetInstance().LogError("ActionServer notify_goal_done failed: " + notifyRet);
          }
          LogIfFailed("publish_status", NativeRclActions.rclcs_action_publish_status(ref serverHandle));
          if (handle.ResultWaiters.Count > 0)
          {
            foreach (var item in handle.ResultWaiters)
            {
              var header = item;
              LogIfFailed(
                "send_result_response",
                NativeRclActions.rcl_action_send_result_response(
                  ref serverHandle, ref header, responseInternals.Handle));
            }
            handle.ResultWaiters.Clear();
          }
        }
      }
      finally
      {
        if (!stored)
        {
          responseEnvelope.Dispose();
        }
      }
    }

    bool IActionServerSpinTarget.TryGetWaitSetCounts(out ActionWaitSetCounts counts)
    {
      lock (mutex)
      {
        if (disposed)
        {
          counts = default(ActionWaitSetCounts);
          return false;
        }
        int ret = NativeRclActions.rcl_action_server_wait_set_get_num_entities(
          ref serverHandle, out UIntPtr sub, out UIntPtr guard, out UIntPtr timer, out UIntPtr cli, out UIntPtr srv);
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

    void IActionServerSpinTarget.ProcessReadyEvents(ActionServerReadyState ready)
    {
      if (ready.GoalExpired) { ExpireGoals(); }
      if (ready.GoalRequestReady) { TakeGoalRequests(); }
      if (ready.CancelRequestReady) { TakeCancelRequests(); }
      if (ready.ResultRequestReady) { TakeResultRequests(); }
    }

    void IActionServerSpinTarget.TakePendingEvents()
    {
      ExpireGoals();
      TakeGoalRequests();
      TakeCancelRequests();
      TakeResultRequests();
    }

    private void ExpireGoals()
    {
      if (neverExpireResults)
      {
        return;
      }
      byte[] expiredIds = new byte[MaxGoalsPerBatch * 16];
      lock (mutex)
      {
        if (disposed) { return; }
        while (true)
        {
          int ret = NativeRclActions.rclcs_action_expire_goals(
            ref serverHandle, expiredIds, (UIntPtr)MaxGoalsPerBatch, out UIntPtr countU);
          if (ret != RclActionRet.Ok) { return; }
          int count = Math.Min((int)countU.ToUInt64(), MaxGoalsPerBatch);
          for (int i = 0; i < count; i++)
          {
            ActionUuid id = ActionUuid.FromBytesAt(expiredIds, i * 16);
            if (goals.TryGetValue(id, out var handle))
            {
              handle.NativeHandle = IntPtr.Zero;
              handle.DisposeTerminalResult();
              handle.ResultWaiters.Clear();
              goals.Remove(id);
            }
          }
          if (count < MaxGoalsPerBatch)
          {
            break;
          }
        }
      }
    }

    private void TakeGoalRequests()
    {
      for (int i = 0; i < MaxEventsPerDirectDrain; i++)
      {
        ActionUuid goalId;
        TGoal goal;
        var header = default(rcl_rmw_request_id_t);
        using (Message req = actionDef.CreateSendGoalRequest())
        {
          var internals = (MessageInternals)req;
          lock (mutex)
          {
            if (disposed) { return; }
            int ret = NativeRclActions.rcl_action_take_goal_request(ref serverHandle, ref header, internals.Handle);
            if (ret == RclActionRet.ServerTakeFailed) { return; }
            if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
            internals.ReadNativeMessage();
            actionDef.ReadSendGoalRequest(req, out byte[] rawId, out goal);
            goalId = ActionUuid.FromBytes(rawId);
          }
        }

        ActionGoalResponse decision = ActionGoalResponse.AcceptAndExecute;
        if (goalId.IsZero)
        {
          // All-zero UUID is reserved for CancelAllGoals semantics; never accept it as a goal ID.
          Ros2csLogger.GetInstance().LogWarning("ActionServer rejecting goal request with all-zero UUID.");
          decision = ActionGoalResponse.Reject;
        }
        else if (goalCallback != null)
        {
          try { decision = goalCallback(goalId, goal); }
          catch (Exception e)
          {
            Ros2csLogger.GetInstance().LogError("ActionServer goal callback error: " + e);
            decision = ActionGoalResponse.Reject;
          }
        }

        bool accepted = decision == ActionGoalResponse.AcceptAndExecute;
        ServerGoalHandle<TAction, TGoal, TResult, TFeedback> handle = null;
        int sec = 0;
        uint nanosec = 0;

        lock (mutex)
        {
          if (disposed) { return; }
          if (accepted)
          {
            IntPtr nativeGoal = NativeRclActions.rclcs_action_accept_new_goal(
              ref serverHandle, goalId.ToBytes(), out sec, out nanosec);
            if (nativeGoal == IntPtr.Zero)
            {
              accepted = false;
            }
            else
            {
              handle = new ServerGoalHandle<TAction, TGoal, TResult, TFeedback>(
                this, goalId, goal, nativeGoal, sec, nanosec);
              int stateRet = NativeRclActions.rcl_action_update_goal_state(nativeGoal, (int)RclActionGoalEvent.Execute);
              if (stateRet == RclActionRet.Ok)
              {
                handle.CachedStatus = ActionGoalStatus.Executing;
              }
              goals[goalId] = handle;
            }
          }

          using (Message resp = actionDef.CreateSendGoalResponse())
          {
            actionDef.WriteSendGoalResponse(resp, accepted, sec, nanosec);
            var internals = (MessageInternals)resp;
            internals.WriteNativeMessage();
            LogIfFailed(
              "send_goal_response",
              NativeRclActions.rcl_action_send_goal_response(ref serverHandle, ref header, internals.Handle));
          }
          if (accepted)
          {
            LogIfFailed("publish_status", NativeRclActions.rclcs_action_publish_status(ref serverHandle));
          }
        }

        if (accepted && (executeAsyncCallback != null || executeCallback != null))
        {
          var captured = handle;
          Task.Run(() => RunExecuteCallbackAsync(captured));
        }
      }
    }

    private async Task RunExecuteCallbackAsync(ServerGoalHandle<TAction, TGoal, TResult, TFeedback> handle)
    {
      try
      {
        if (executeAsyncCallback != null)
        {
          await executeAsyncCallback(handle).ConfigureAwait(false);
        }
        else if (executeCallback != null)
        {
          executeCallback(handle);
        }
        if (handle.IsActive)
        {
          Ros2csLogger.GetInstance().LogWarning(
            "ActionServer execute callback returned without terminating goal " + handle.GoalId + "; aborting goal.");
          handle.Abort(new TResult());
        }
      }
      catch (Exception e)
      {
        Ros2csLogger.GetInstance().LogError("ActionServer execute callback error: " + e);
        if (handle.IsActive)
        {
          try { handle.Abort(new TResult()); }
          catch (Exception abortError) { Ros2csLogger.GetInstance().LogError("ActionServer auto-abort error: " + abortError); }
        }
      }
    }

    private void TakeCancelRequests()
    {
      byte[] reqId = new byte[16];
      for (int n = 0; n < MaxEventsPerDirectDrain; n++)
      {
        var header = default(rcl_rmw_request_id_t);
        sbyte returnCode;
        var candidates = new List<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>>();
        lock (mutex)
        {
          if (disposed) { return; }
          int takeRet = NativeRclActions.rclcs_action_take_cancel_request(
            ref serverHandle, ref header, reqId, out int sec, out uint nanosec);
          if (takeRet == RclActionRet.ServerTakeFailed) { return; }
          if (takeRet != RclActionRet.Ok) { Utils.CheckReturnEnum(takeRet); }

          IntPtr idsPtr = IntPtr.Zero;
          IntPtr secsPtr = IntPtr.Zero;
          IntPtr nsecsPtr = IntPtr.Zero;
          try
          {
            int procRet = NativeRclActions.rclcs_action_process_cancel_request(
              ref serverHandle, reqId, sec, nanosec, out returnCode,
              out idsPtr, out secsPtr, out nsecsPtr, out UIntPtr totalU);
            if (procRet != RclActionRet.Ok) { Utils.CheckReturnEnum(procRet); }
            int count = checked((int)totalU.ToUInt64());
            if (count > 0 && idsPtr != IntPtr.Zero)
            {
              byte[] candidateIds = new byte[count * 16];
              Marshal.Copy(idsPtr, candidateIds, 0, candidateIds.Length);
              for (int i = 0; i < count; i++)
              {
                ActionUuid id = ActionUuid.FromBytesAt(candidateIds, i * 16);
                if (goals.TryGetValue(id, out var handle))
                {
                  candidates.Add(handle);
                }
              }
            }
          }
          finally
          {
            if (idsPtr != IntPtr.Zero) { NativeRclActions.rclcs_action_free_buffer(idsPtr); }
            if (secsPtr != IntPtr.Zero) { NativeRclActions.rclcs_action_free_buffer(secsPtr); }
            if (nsecsPtr != IntPtr.Zero) { NativeRclActions.rclcs_action_free_buffer(nsecsPtr); }
          }
        }

        var callbackAccepted = new List<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>>();
        foreach (var handle in candidates)
        {
          ActionCancelResponse decision = ActionCancelResponse.Reject;
          if (cancelCallback != null)
          {
            try { decision = cancelCallback(handle); }
            catch (Exception e) { Ros2csLogger.GetInstance().LogError("ActionServer cancel callback error: " + e); }
          }
          if (decision == ActionCancelResponse.Accept)
          {
            callbackAccepted.Add(handle);
          }
        }

        var actuallyCanceled = new List<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>>();
        lock (mutex)
        {
          if (disposed) { return; }
          foreach (var handle in callbackAccepted)
          {
            if (goals.TryGetValue(handle.GoalId, out var current)
                && ReferenceEquals(current, handle)
                && current.NativeHandle != IntPtr.Zero
                && current.CachedStatus != ActionGoalStatus.Succeeded
                && current.CachedStatus != ActionGoalStatus.Aborted
                && current.CachedStatus != ActionGoalStatus.Canceled)
            {
              int stateRet = NativeRclActions.rcl_action_update_goal_state(
                current.NativeHandle, (int)RclActionGoalEvent.CancelGoal);
              if (stateRet == RclActionRet.Ok)
              {
                current.CachedStatus = ActionGoalStatus.Canceling;
                current.MarkCancelRequested();
                actuallyCanceled.Add(current);
              }
            }
          }
          byte[] acceptedIds = new byte[actuallyCanceled.Count * 16];
          int[] acceptedSecs = new int[actuallyCanceled.Count];
          uint[] acceptedNsecs = new uint[actuallyCanceled.Count];
          for (int i = 0; i < actuallyCanceled.Count; i++)
          {
            var g = actuallyCanceled[i];
            Buffer.BlockCopy(g.GoalId.ToBytes(), 0, acceptedIds, i * 16, 16);
            acceptedSecs[i] = g.StampSec;
            acceptedNsecs[i] = g.StampNanosec;
          }
          if (actuallyCanceled.Count > 0)
          {
            returnCode = (sbyte)ActionCancelErrorCode.None;
            LogIfFailed("publish_status", NativeRclActions.rclcs_action_publish_status(ref serverHandle));
          }
          else if (callbackAccepted.Count > 0)
          {
            // Goal reached a terminal state while cancelCallback ran outside the lock.
            returnCode = (sbyte)ActionCancelErrorCode.GoalTerminated;
          }
          else if (candidates.Count > 0)
          {
            returnCode = (sbyte)ActionCancelErrorCode.Rejected;
          }
          LogIfFailed(
            "send_cancel_response",
            NativeRclActions.rclcs_action_send_cancel_response(
              ref serverHandle, ref header, returnCode,
              acceptedIds, acceptedSecs, acceptedNsecs, (UIntPtr)actuallyCanceled.Count));
        }
      }
    }

    private void TakeResultRequests()
    {
      for (int i = 0; i < MaxEventsPerDirectDrain; i++)
      {
        var header = default(rcl_rmw_request_id_t);
        bool sendUnknown = false;
        using (Message req = actionDef.CreateGetResultRequest())
        {
          var internals = (MessageInternals)req;
          lock (mutex)
          {
            if (disposed) { return; }
            int ret = NativeRclActions.rcl_action_take_result_request(ref serverHandle, ref header, internals.Handle);
            if (ret == RclActionRet.ServerTakeFailed) { return; }
            if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
            internals.ReadNativeMessage();
            actionDef.ReadGetResultRequest(req, out byte[] rawId);
            ActionUuid id = ActionUuid.FromBytes(rawId);
            if (!goals.TryGetValue(id, out var handle))
            {
              sendUnknown = true;
            }
            else if (handle.TerminalResultResponse != null)
            {
              var responseInternals = (MessageInternals)handle.TerminalResultResponse;
              LogIfFailed(
                "send_result_response",
                NativeRclActions.rcl_action_send_result_response(
                  ref serverHandle, ref header, responseInternals.Handle));
            }
            else
            {
              handle.ResultWaiters.Add(header);
            }
          }
        }
        if (sendUnknown)
        {
          SendResultResponse(header, ActionGoalStatus.Unknown, default(TResult));
        }
      }
    }

    private void SendResultResponse(rcl_rmw_request_id_t header, ActionGoalStatus status, TResult result)
    {
      using (Message resp = actionDef.CreateGetResultResponse())
      {
        actionDef.WriteGetResultResponse(resp, (sbyte)status, result != null ? result : new TResult());
        var internals = (MessageInternals)resp;
        lock (mutex)
        {
          if (disposed) { return; }
          LogIfFailed(
            "send_result_response",
            NativeRclActions.rcl_action_send_result_response(ref serverHandle, ref header, internals.Handle));
        }
      }
    }
  }
}
