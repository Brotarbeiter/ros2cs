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
using ROS2.Internal;

namespace ROS2
{
  public partial class ActionClient<TAction, TGoal, TResult, TFeedback>
  {
    private const int MaxBufferedFeedbackGoals = 256;
    private const int MaxBufferedFeedbackPerGoal = 64;
    private const int MaxFeedbackDrainBatch = 64;
    private const long FeedbackDrainBudgetMs = 5;
    private const int MaxTerminalDrainBatches = 4;

    private readonly Dictionary<ActionUuid, PendingGoalRequest> pendingGoalsById =
      new Dictionary<ActionUuid, PendingGoalRequest>();
    private readonly Dictionary<ActionUuid, Queue<TFeedback>> pendingFeedbackBuffers =
      new Dictionary<ActionUuid, Queue<TFeedback>>();
    private volatile bool hasPendingTerminalDrain;

    bool IActionClientSpinTarget.HasPendingTerminalDrain { get { return hasPendingTerminalDrain; } }

    internal bool HasPendingTerminalDrainForTests { get { return hasPendingTerminalDrain; } }

    internal bool IsGoalTrackedForTests(ActionUuid id)
    {
      lock (mutex) { return trackedGoals.ContainsKey(id); }
    }

    internal bool MarkTerminalPendingDrainForTests(ActionUuid id)
    {
      bool marked = false;
      List<ActionUuid> truncatedIds = null;
      lock (mutex)
      {
        if (trackedGoals.TryGetValue(id, out TrackedGoal tracked))
        {
          marked = RetireTerminalGoalLocked(id, tracked, drainReachedEmpty: false, ref truncatedIds);
        }
      }
      LogTruncatedFeedbackWarnings(truncatedIds);
      if (marked) { Ros2cs.WakeSpin(); }
      return marked;
    }

    private void ClearPendingFeedbackStateLocked()
    {
      pendingGoalsById.Clear();
      hasPendingTerminalDrain = false;
      foreach (var queue in pendingFeedbackBuffers.Values)
      {
        DisposeFeedbackQueue(queue);
      }
      pendingFeedbackBuffers.Clear();
    }

    internal void RecordPendingStatusForTests(ActionUuid id, ActionGoalStatus status)
    {
      lock (mutex)
      {
        RecordPendingStatusLocked(id, status);
      }
    }

    private void RecordPendingStatusLocked(ActionUuid id, ActionGoalStatus status)
    {
      // Store control status directly on PendingGoalRequest with no feedback-buffer cap.
      if (pendingGoalsById.TryGetValue(id, out PendingGoalRequest pending))
      {
        pending.EarlyStatus = status;
      }
    }

    private static void DisposeFeedbackQueue(Queue<TFeedback> queue)
    {
      if (queue == null) { return; }
      while (queue.Count > 0)
      {
        TFeedback item = queue.Dequeue();
        try { item?.Dispose(); }
        catch { }
      }
    }

    internal void BufferPendingFeedbackForTests(ActionUuid id, TFeedback fb)
    {
      lock (mutex)
      {
        BufferPendingFeedbackLocked(id, fb);
      }
    }

    internal void RegisterPendingGoalIdForTests(ActionUuid id)
    {
      lock (mutex)
      {
        pendingGoalsById[id] = new PendingGoalRequest { GoalId = id };
      }
    }

    internal int GetPendingFeedbackBufferCountForTests(ActionUuid id)
    {
      lock (mutex)
      {
        return pendingFeedbackBuffers.TryGetValue(id, out var queue) ? queue.Count : 0;
      }
    }

    private void BufferPendingFeedbackLocked(ActionUuid id, TFeedback fb)
    {
      if (!pendingGoalsById.ContainsKey(id))
      {
        fb?.Dispose();
        return;
      }
      if (!pendingFeedbackBuffers.TryGetValue(id, out Queue<TFeedback> queue))
      {
        if (pendingFeedbackBuffers.Count >= MaxBufferedFeedbackGoals)
        {
          fb?.Dispose();
          return;
        }
        queue = new Queue<TFeedback>();
        pendingFeedbackBuffers[id] = queue;
      }
      while (queue.Count >= MaxBufferedFeedbackPerGoal)
      {
        TFeedback oldest = queue.Dequeue();
        try { oldest?.Dispose(); }
        catch { }
      }
      queue.Enqueue(fb);
    }

    private List<Action> BuildBufferedCallbacksLocked(ActionUuid id, Action<TFeedback> callback, bool accepted)
    {
      if (!pendingFeedbackBuffers.TryGetValue(id, out Queue<TFeedback> queue))
      {
        return null;
      }
      pendingFeedbackBuffers.Remove(id);
      if (!accepted || callback == null)
      {
        DisposeFeedbackQueue(queue);
        return null;
      }
      var callbacks = new List<Action>(queue.Count);
      while (queue.Count > 0)
      {
        TFeedback capturedFb = queue.Dequeue();
        Action<TFeedback> capturedCb = callback;
        callbacks.Add(() =>
        {
          try { capturedCb(capturedFb); }
          catch (Exception e) { Ros2csLogger.GetInstance().LogError("ActionClient feedback callback error: " + e); }
        });
      }
      return callbacks;
    }

    private bool TryTakeOneFeedbackLocked(out Action<TFeedback> cb, out TFeedback fb)
    {
      cb = null;
      fb = default(TFeedback);
      using (Message msg = actionDef.CreateFeedbackMessage())
      {
        var internals = (MessageInternals)msg;
        int ret = NativeRclActions.rcl_action_take_feedback(ref clientHandle, internals.Handle);
        if (ret == RclActionRet.ClientTakeFailed) { return false; }
        if (ret != RclActionRet.Ok) { Utils.CheckReturnEnum(ret); }
        internals.ReadNativeMessage();
        actionDef.ReadFeedbackMessage(msg, out byte[] rawId, out fb);
        ActionUuid id = ActionUuid.FromBytes(rawId);
        if (trackedGoals.TryGetValue(id, out TrackedGoal tracked))
        {
          cb = tracked.FeedbackCallback;
          return true;
        }
        BufferPendingFeedbackLocked(id, fb);
        fb = default(TFeedback);
        return true;
      }
    }

    private List<Action> DrainQueuedFeedbacksLocked(out bool reachedEmpty)
    {
      List<Action> callbacks = null;
      reachedEmpty = false;
      var watch = Stopwatch.StartNew();
      for (int count = 0; count < MaxFeedbackDrainBatch; count++)
      {
        if (disposed) { return callbacks; }
        if (count > 0 && watch.ElapsedMilliseconds >= FeedbackDrainBudgetMs) { return callbacks; }
        if (!TryTakeOneFeedbackLocked(out Action<TFeedback> cb, out TFeedback fb))
        {
          reachedEmpty = true;
          return callbacks;
        }
        if (cb != null)
        {
          if (callbacks == null) { callbacks = new List<Action>(); }
          var capturedCb = cb;
          var capturedFb = fb;
          callbacks.Add(() =>
          {
            try { capturedCb(capturedFb); }
            catch (Exception e) { Ros2csLogger.GetInstance().LogError("ActionClient feedback callback error: " + e); }
          });
        }
      }
      return callbacks;
    }

    // Terminal goals drain at most MaxTerminalDrainBatches bounded batches (64 messages / 5 ms each)
    // so sustained feedback floods cannot starve execution or retain callbacks indefinitely.
    // Callers log warnings outside mutex so user logger callbacks cannot invert ActionClient/waitSetMutex lock order.
    private static void LogTruncatedFeedbackWarnings(List<ActionUuid> truncatedIds)
    {
      if (truncatedIds == null) { return; }
      var logger = Ros2csLogger.GetInstance();
      for (int i = 0; i < truncatedIds.Count; i++)
      {
        logger.LogWarning(
          "ActionClient retiring terminal goal " + truncatedIds[i].ToHexString() +
          " after " + MaxTerminalDrainBatches + " bounded feedback drain batches; remaining queued feedback may be dropped.");
      }
    }

    private bool RetireTerminalGoalLocked(
      ActionUuid id, TrackedGoal tracked, bool drainReachedEmpty, ref List<ActionUuid> truncatedIds)
    {
      if (drainReachedEmpty || tracked.TerminalDrainBatches >= MaxTerminalDrainBatches)
      {
        if (!drainReachedEmpty)
        {
          if (truncatedIds == null) { truncatedIds = new List<ActionUuid>(); }
          truncatedIds.Add(id);
        }
        tracked.FeedbackCallback = null;
        trackedGoals.Remove(id);
        return false;
      }
      tracked.TerminalPendingDrain = true;
      tracked.TerminalDrainBatches++;
      hasPendingTerminalDrain = true;
      return true;
    }

    private bool RetireDrainedTerminalGoalsLocked(bool reachedEmpty, ref List<ActionUuid> truncatedIds)
    {
      List<ActionUuid> toRemove = null;
      bool stillPending = false;
      foreach (var pair in trackedGoals)
      {
        if (pair.Value.TerminalPendingDrain)
        {
          if (!reachedEmpty)
          {
            pair.Value.TerminalDrainBatches++;
            if (pair.Value.TerminalDrainBatches < MaxTerminalDrainBatches)
            {
              stillPending = true;
              continue;
            }
            if (truncatedIds == null) { truncatedIds = new List<ActionUuid>(); }
            truncatedIds.Add(pair.Key);
          }
          pair.Value.FeedbackCallback = null;
          if (toRemove == null) { toRemove = new List<ActionUuid>(); }
          toRemove.Add(pair.Key);
        }
      }
      if (toRemove != null)
      {
        for (int i = 0; i < toRemove.Count; i++)
        {
          trackedGoals.Remove(toRemove[i]);
        }
      }
      hasPendingTerminalDrain = stillPending;
      return stillPending;
    }
  }
}
