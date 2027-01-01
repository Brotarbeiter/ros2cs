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
using NUnit.Framework;
using ROS2;
using ROS2.Internal;
using example_interfaces.action;

namespace ROS2Test
{
  public partial class ActionTest
  {
    [Test]
    public void ZeroGoalIdRejectedOnClientAndServer()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        string actionName = "/ros2cs_action_zero_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_zero_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_zero_cli_" + Guid.NewGuid().ToString("N")))
        {
          int goalCallbackCount = 0;
          using (var activeEntered = new ManualResetEventSlim(false))
          {
            serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              actionName,
              (id, goal) =>
              {
                Interlocked.Increment(ref goalCallbackCount);
                return ActionGoalResponse.AcceptAndExecute;
              },
              handle =>
              {
                activeEntered.Set();
                var sw = Stopwatch.StartNew();
                while (!handle.IsCancelRequested && sw.ElapsedMilliseconds < 10000)
                {
                  Thread.Sleep(10);
                }
                if (handle.IsCancelRequested) { handle.Canceled(new Fibonacci_Result { Sequence = new[] { 0 } }); }
                else { handle.Succeed(new Fibonacci_Result { Sequence = new[] { 1 } }); }
              },
              handle => ActionCancelResponse.Accept);

            var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
            var nodes = new List<INode> { serverNode, clientNode };
            Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

            // Client API rejects both ActionUuid.Zero and default(ActionUuid).
            Assert.Throws<ArgumentException>(() => client.SendGoalAsync(new Fibonacci_Goal { Order = 1 }, goalId: ActionUuid.Zero));
            Assert.Throws<ArgumentException>(() => client.SendGoalAsync(new Fibonacci_Goal { Order = 1 }, goalId: default(ActionUuid)));

            // Start a real active goal and send a raw zero-UUID goal request directly over rcl_action.
            var activeTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 10 });
            SpinUntil(nodes, () => activeTask.IsCompleted, "active goal accepted");
            var activeHandle = activeTask.GetAwaiter().GetResult();
            Assert.That(activeEntered.Wait(5000), Is.True);
            Assert.That(Volatile.Read(ref goalCallbackCount), Is.EqualTo(1));

            var def = new Fibonacci();
            using (var rawReq = def.CreateSendGoalRequest())
            {
              def.WriteSendGoalRequest(rawReq, ActionUuid.Zero.ToBytes(), new Fibonacci_Goal { Order = 1 });
              var internals = (MessageInternals)rawReq;
              rcl_action_client_t rawHandle = client.Handle;
              Assert.That(NativeRclActions.rcl_action_send_goal_request(ref rawHandle, internals.Handle, out _), Is.EqualTo(RclActionRet.Ok));
            }
            // Pump server briefly; server must reject zero-UUID request without calling goalCallback or touching active goal.
            var pump = Stopwatch.StartNew();
            while (pump.ElapsedMilliseconds < 250)
            {
              Ros2cs.SpinOnce(nodes, 0.02);
            }
            Assert.That(Volatile.Read(ref goalCallbackCount), Is.EqualTo(1));
            Assert.That(activeHandle.Status, Is.Not.EqualTo(ActionGoalStatus.Canceled));

            var cancelTask = activeHandle.CancelGoalAsync();
            SpinUntil(nodes, () => cancelTask.IsCompleted, "active goal cancel");
            Assert.That(cancelTask.GetAwaiter().GetResult().ReturnCode, Is.EqualTo(ActionCancelErrorCode.None));
            var resTask = activeHandle.GetResultAsync();
            SpinUntil(nodes, () => resTask.IsCompleted, "active goal canceled result");
            Assert.That(resTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Canceled));
          }
        }
      }
      finally { if (Ros2cs.Ok()) { Ros2cs.Shutdown(); } }
    }

    [Test]
    public void NullExecuteCallbackThrowsArgumentNullException()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_nullcb_" + Guid.NewGuid().ToString("N")))
        {
          Action<ServerGoalHandle<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>> syncNull = null;
          Func<ServerGoalHandle<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>, Task> asyncNull = null;
          Assert.Throws<ArgumentNullException>(() =>
            serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              "/ros2cs_action_null_sync", null, syncNull));
          Assert.Throws<ArgumentNullException>(() =>
            serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              "/ros2cs_action_null_async", null, asyncNull));
          // Force GC finalizers to confirm rejected ActionServer and ActionClient instances never crash Dispose(false, false).
          Assert.Throws<ArgumentException>(() =>
            serverNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(""));
          GC.Collect();
          GC.WaitForPendingFinalizers();
          GC.Collect();
        }
      }
      finally { if (Ros2cs.Ok()) { Ros2cs.Shutdown(); } }
    }

    [Test]
    public void EarlyTerminalStatusAndBufferedFeedbackBeforeGoalResponseDoNotDropOrDeadlock()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        string actionName = "/ros2cs_action_early_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_early_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_early_cli_" + Guid.NewGuid().ToString("N")))
        {
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle => handle.Succeed(new Fibonacci_Result { Sequence = new[] { 9 } }));

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var earlyId = ActionUuid.NewRandom();
          Task<ClientGoalHandle<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>> goalTask = null;
          int callbackRan = 0;
          bool callbackSawCompletedTask = false;
          goalTask = client.SendGoalAsync(
            new Fibonacci_Goal { Order = 1 },
            fb =>
            {
              // Reading the goal task inside a buffered feedback callback must not deadlock.
              var h = goalTask.GetAwaiter().GetResult();
              callbackSawCompletedTask = h.Accepted && h.Status == ActionGoalStatus.Succeeded;
              Interlocked.Increment(ref callbackRan);
            },
            goalId: earlyId);
          client.BufferPendingFeedbackForTests(earlyId, new Fibonacci_Feedback { Sequence = new[] { 7 } });
          client.RecordPendingStatusForTests(earlyId, ActionGoalStatus.Succeeded);

          SpinUntil(nodes, () => goalTask.IsCompleted, "early terminal goal response");
          var handle = goalTask.GetAwaiter().GetResult();
          Assert.That(handle.Accepted, Is.True);
          Assert.That(handle.Status, Is.EqualTo(ActionGoalStatus.Succeeded));
          Assert.That(Volatile.Read(ref callbackRan), Is.EqualTo(1));
          Assert.That(callbackSawCompletedTask, Is.True);
        }
      }
      finally { if (Ros2cs.Ok()) { Ros2cs.Shutdown(); } }
    }

    [Test]
    public void WaitSetRetiresTerminalPendingDrainWithoutFurtherFeedbackEvents()
    {
      string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
      if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
      Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "waitset");
      try
      {
        Ros2cs.Init();
        string actionName = "/ros2cs_action_wsretire_" + Guid.NewGuid().ToString("N");
        using (var release = new ManualResetEventSlim(false))
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_wsr_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_wsr_cli_" + Guid.NewGuid().ToString("N")))
        {
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle =>
            {
              release.Wait(TimeSpan.FromSeconds(5));
              handle.Succeed(new Fibonacci_Result { Sequence = new[] { 1 } });
            });

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var goalId = ActionUuid.NewRandom();
          var goalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 }, _ => { }, goalId: goalId);
          SpinUntil(nodes, () => goalTask.IsCompleted, "waitset retire goal accepted");
          // Drain any initial Accepted status so the feedback/status queues are completely idle.
          Ros2cs.SpinOnce(clientNode, 0.05);
          Assert.That(client.IsGoalTrackedForTests(goalId), Is.True);

          Assert.That(client.MarkTerminalPendingDrainForTests(goalId), Is.True);
          Assert.That(client.HasPendingTerminalDrainForTests, Is.True);

          var sw = Stopwatch.StartNew();
          Ros2cs.SpinOnce(clientNode, 5.0);
          sw.Stop();
          release.Set();
          Assert.That(sw.ElapsedMilliseconds, Is.LessThan(1500), "WaitSet did not wake promptly for pending terminal drain");
          Assert.That(client.IsGoalTrackedForTests(goalId), Is.False);
          Assert.That(client.HasPendingTerminalDrainForTests, Is.False);
        }
      }
      finally
      {
        if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
        Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousFallback);
      }
    }

    [Test]
    public void ConcurrentDisposeDuringFeedbackDrainDoesNotThrowOrDeadlock()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        string actionName = "/ros2cs_action_dispdrain_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_dd_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_dd_cli_" + Guid.NewGuid().ToString("N")))
        {
          int stopFlood = 0;
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle =>
            {
              using (var fb = new Fibonacci_Feedback { Sequence = new[] { 1 } })
              {
                while (Volatile.Read(ref stopFlood) == 0) { handle.PublishFeedback(fb); }
              }
              handle.Succeed(new Fibonacci_Result { Sequence = new[] { 1 } });
            });

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var goalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 }, _ => { });
          SpinUntil(nodes, () => goalTask.IsCompleted, "flood drain goal accepted");
          var disposeTask = Task.Run(() =>
          {
            Thread.Sleep(20);
            client.Dispose();
          });
          var sw = Stopwatch.StartNew();
          try
          {
            while (!disposeTask.IsCompleted && sw.ElapsedMilliseconds < 3000)
            {
              Ros2cs.SpinOnce(nodes, 0.01);
            }
            Assert.That(disposeTask.Wait(2000), Is.True, "Concurrent client.Dispose deadlocked during feedback drain");
          }
          finally
          {
            Volatile.Write(ref stopFlood, 1);
          }
        }
      }
      finally { if (Ros2cs.Ok()) { Ros2cs.Shutdown(); } }
    }

    [Test]
    public void ServerGoalHandleBecomesInactiveAfterServerDispose()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        string actionName = "/ros2cs_action_inactive_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_inact_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_inact_cli_" + Guid.NewGuid().ToString("N")))
        {
          ServerGoalHandle<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback> activeHandle = null;
          using (var entered = new ManualResetEventSlim(false))
          using (var release = new ManualResetEventSlim(false))
          {
            var server = serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              actionName,
              (id, goal) => ActionGoalResponse.AcceptAndExecute,
              handle =>
              {
                activeHandle = handle;
                entered.Set();
                release.Wait(TimeSpan.FromSeconds(5));
              });
            var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
            var nodes = new List<INode> { serverNode, clientNode };
            Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

            var goalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 });
            SpinUntil(nodes, () => goalTask.IsCompleted && entered.IsSet, "goal active on server");
            Assert.That(activeHandle.IsActive, Is.True);

            server.Dispose();
            Assert.That(activeHandle.IsActive, Is.False);
            release.Set();
          }
        }
      }
      finally
      {
        if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
      }
    }

    [Test]
    public void PendingFeedbackBufferAndOver32ConcurrentGoalsPreserveFeedback()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        string actionName = "/ros2cs_action_conc_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_conc_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_conc_cli_" + Guid.NewGuid().ToString("N")))
        {
          using var goalQos = new QualityOfServiceProfile(QosPresetProfile.SERVICES_DEFAULT);
          using var resultQos = new QualityOfServiceProfile(QosPresetProfile.SERVICES_DEFAULT);
          using var feedbackQos = new QualityOfServiceProfile(QosPresetProfile.DEFAULT);
          goalQos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 64);
          resultQos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 64);
          feedbackQos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 256);

          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle =>
            {
              for (int i = 1; i <= 3; i++)
              {
                using (var fb = new Fibonacci_Feedback { Sequence = new[] { handle.Goal.Order, i } })
                {
                  handle.PublishFeedback(fb);
                }
              }
              using (var res = new Fibonacci_Result { Sequence = new[] { handle.Goal.Order } })
              {
                handle.Succeed(res);
              }
            },
            goalServiceQos: goalQos,
            resultServiceQos: resultQos,
            feedbackTopicQos: feedbackQos);

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            goalServiceQos: goalQos,
            resultServiceQos: resultQos,
            feedbackTopicQos: feedbackQos);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          // Verify unknown goal feedback is dropped while pending goal feedback is bounded and retained.
          var unknownId = ActionUuid.NewRandom();
          var unknownFb = new Fibonacci_Feedback { Sequence = new[] { 99 } };
          client.BufferPendingFeedbackForTests(unknownId, unknownFb);
          Assert.That(unknownFb.IsDisposed, Is.True);
          Assert.That(client.GetPendingFeedbackBufferCountForTests(unknownId), Is.EqualTo(0));

          var pendingId = ActionUuid.NewRandom();
          client.RegisterPendingGoalIdForTests(pendingId);
          for (int i = 0; i < 80; i++)
          {
            client.BufferPendingFeedbackForTests(pendingId, new Fibonacci_Feedback { Sequence = new[] { i } });
          }
          Assert.That(client.GetPendingFeedbackBufferCountForTests(pendingId), Is.EqualTo(64));

          // Send 40 concurrent goals (> MaxEventsPerDirectDrain = 32); every goal must deliver all 3 feedbacks.
          const int goalCount = 40;
          var goalTasks = new Task<ClientGoalHandle<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>>[goalCount];
          var fbCounts = new int[goalCount];
          for (int g = 0; g < goalCount; g++)
          {
            int idx = g;
            goalTasks[g] = client.SendGoalAsync(
              new Fibonacci_Goal { Order = idx },
              fb => Interlocked.Increment(ref fbCounts[idx]));
          }
          SpinUntil(nodes, () => Array.TrueForAll(goalTasks, t => t.IsCompleted), "40 goal responses");
          var resultTasks = new Task<ActionResultResponse<Fibonacci_Result>>[goalCount];
          for (int g = 0; g < goalCount; g++)
          {
            var gh = goalTasks[g].GetAwaiter().GetResult();
            Assert.That(gh.Accepted, Is.True);
            resultTasks[g] = gh.GetResultAsync();
          }
          SpinUntil(nodes, () => Array.TrueForAll(resultTasks, t => t.IsCompleted), "40 goal results");
          Ros2cs.SpinOnce(nodes, 0.02);
          for (int g = 0; g < goalCount; g++)
          {
            Assert.That(resultTasks[g].GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));
            Assert.That(Volatile.Read(ref fbCounts[g]), Is.EqualTo(3), $"goal {g} feedback count mismatch");
          }
          client.Dispose();
          Assert.That(client.GetPendingFeedbackBufferCountForTests(pendingId), Is.EqualTo(0));
        }
      }
      finally
      {
        if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
      }
    }

    [Test]
    public void HighRateFeedbackDoesNotStarveResultOrDispose()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        string actionName = "/ros2cs_action_flood_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_flood_srv_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_flood_cli_" + Guid.NewGuid().ToString("N")))
        {
          int stopFlood = 0;
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle =>
            {
              if (handle.Goal.Order == 1)
              {
                using (var fb = new Fibonacci_Feedback { Sequence = new[] { 1 } })
                {
                  while (Volatile.Read(ref stopFlood) == 0 && !handle.IsCancelRequested)
                  {
                    handle.PublishFeedback(fb);
                  }
                }
                handle.Succeed(new Fibonacci_Result { Sequence = new[] { 1 } });
              }
              else
              {
                handle.Succeed(new Fibonacci_Result { Sequence = new[] { 2 } });
              }
            });

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var floodGoal = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 }, _ => { });
          SpinUntil(nodes, () => floodGoal.IsCompleted, "flood goal accepted");
          Thread.Sleep(50);

          var quickGoal = client.SendGoalAsync(new Fibonacci_Goal { Order = 2 });
          SpinUntil(nodes, () => quickGoal.IsCompleted, "quick goal accepted during flood");
          var quickResult = quickGoal.GetAwaiter().GetResult().GetResultAsync();
          SpinUntil(nodes, () => quickResult.IsCompleted, "quick result during flood");
          Assert.That(quickResult.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));

          var sw = Stopwatch.StartNew();
          try
          {
            client.Dispose();
            sw.Stop();
            Assert.That(sw.ElapsedMilliseconds, Is.LessThan(2000), "Dispose blocked by feedback flood: " + sw.ElapsedMilliseconds + "ms");
          }
          finally
          {
            Volatile.Write(ref stopFlood, 1);
          }
        }
      }
      finally
      {
        if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
      }
    }
  }
}
