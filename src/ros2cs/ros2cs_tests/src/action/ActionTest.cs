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
using example_interfaces.action;

namespace ROS2Test
{
  [TestFixture]
  public class ActionTest
  {
    private const int SpinTimeoutMs = 15000;

    [Test]
    public void ActionUuidUsesRawBigEndianBytes()
    {
      Guid guid = new Guid("01020304-0506-0708-090a-0b0c0d0e0f10");
      ActionUuid uuid = ActionUuid.FromGuid(guid);
      Assert.That(uuid.ToBytes(), Is.EqualTo(new byte[]
      {
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
        0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x10
      }));
      Assert.That(uuid.ToGuid(), Is.EqualTo(guid));
      Assert.That(uuid.ToHexString(), Is.EqualTo("0102030405060708090a0b0c0d0e0f10"));
      ActionUuid copy = ActionUuid.FromBytes(uuid.ToBytes());
      Assert.That(copy, Is.EqualTo(uuid));
    }

    [Test]
    public void FibonacciRoundtripWithFeedbackAndResult()
    {
      RunFibonacciRoundtrip(directMode: false);
    }

    [Test]
    public void FibonacciRoundtripInDirectSpinMode()
    {
      RunFibonacciRoundtrip(directMode: true);
    }

    private static void RunFibonacciRoundtrip(bool directMode)
    {
      string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
      if (Ros2cs.Ok())
      {
        Ros2cs.Shutdown();
      }
      Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", directMode ? "direct" : "waitset");
      try
      {
        Ros2cs.Init();
        string actionName = "/ros2cs_action_fib_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_fib_server_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_fib_client_" + Guid.NewGuid().ToString("N")))
        {
          var server = serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => goal.Order >= 0 ? ActionGoalResponse.AcceptAndExecute : ActionGoalResponse.Reject,
            handle =>
            {
              var seq = new List<int> { 0, 1 };
              for (int i = 1; i < handle.Goal.Order; i++)
              {
                seq.Add(seq[i] + seq[i - 1]);
                handle.PublishFeedback(new Fibonacci_Feedback { Sequence = seq.ToArray() });
                Thread.Sleep(5);
              }
              handle.Succeed(new Fibonacci_Result { Sequence = seq.ToArray() });
            });
          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };

          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var feedbackSnapshots = new List<int[]>();
          var goalTask = client.SendGoalAsync(
            new Fibonacci_Goal { Order = 5 },
            fb => { lock (feedbackSnapshots) { feedbackSnapshots.Add(fb.Sequence); } });

          SpinUntil(nodes, () => goalTask.IsCompleted, "goal response");
          var goalHandle = goalTask.GetAwaiter().GetResult();
          Assert.That(goalHandle.Accepted, Is.True);

          var resultTask = goalHandle.GetResultAsync();
          SpinUntil(nodes, () => resultTask.IsCompleted, "action result");
          var result = resultTask.GetAwaiter().GetResult();
          Assert.That(result.Status, Is.EqualTo(ActionGoalStatus.Succeeded));
          Assert.That(result.Result.Sequence, Is.EqualTo(new[] { 0, 1, 1, 2, 3, 5 }));
          lock (feedbackSnapshots)
          {
            Assert.That(feedbackSnapshots.Count, Is.GreaterThanOrEqualTo(1));
          }

          var rejectTask = client.SendGoalAsync(new Fibonacci_Goal { Order = -1 });
          SpinUntil(nodes, () => rejectTask.IsCompleted, "reject response");
          Assert.That(rejectTask.GetAwaiter().GetResult().Accepted, Is.False);

          var unknownTask = client.SendGetResultAsync(ActionUuid.NewRandom());
          SpinUntil(nodes, () => unknownTask.IsCompleted, "unknown result");
          Assert.That(unknownTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Unknown));

          client.Dispose();
          server.Dispose();
        }
      }
      finally
      {
        if (Ros2cs.Ok())
        {
          Ros2cs.Shutdown();
        }
        Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousFallback);
      }
    }

    [Test]
    public void ActionCancelAndAbortAndDisposeSafety()
    {
      string actionName = "/ros2cs_action_ctrl_" + Guid.NewGuid().ToString("N");
      if (!Ros2cs.Ok())
      {
        Ros2cs.Init();
      }
      try
      {
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_ctrl_server_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_ctrl_client_" + Guid.NewGuid().ToString("N")))
        {
          using (var cancelEntered = new ManualResetEventSlim())
          using (var releaseAbort = new ManualResetEventSlim())
          {
            serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              actionName,
              (id, goal) => ActionGoalResponse.AcceptAndExecute,
              handle =>
              {
                if (handle.Goal.Order == 99)
                {
                  handle.Abort(new Fibonacci_Result { Sequence = new[] { -99 } });
                  return;
                }
                cancelEntered.Set();
                var sw = Stopwatch.StartNew();
                while (!handle.IsCancelRequested && sw.ElapsedMilliseconds < 10000)
                {
                  Thread.Sleep(10);
                }
                if (handle.IsCancelRequested)
                {
                  handle.Canceled(new Fibonacci_Result { Sequence = new[] { 0 } });
                }
                else
                {
                  handle.Abort(new Fibonacci_Result { Sequence = new[] { -1 } });
                }
              },
              handle => ActionCancelResponse.Accept);

            var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
            var nodes = new List<INode> { serverNode, clientNode };
            Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

            // Abort path.
            var abortGoalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 99 });
            SpinUntil(nodes, () => abortGoalTask.IsCompleted, "abort goal accepted");
            var abortHandle = abortGoalTask.GetAwaiter().GetResult();
            var abortResultTask = abortHandle.GetResultAsync();
            SpinUntil(nodes, () => abortResultTask.IsCompleted, "abort result");
            Assert.That(abortResultTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Aborted));

            // Cancel path.
            var cancelGoalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 10 });
            SpinUntil(nodes, () => cancelGoalTask.IsCompleted, "cancel goal accepted");
            var cancelHandle = cancelGoalTask.GetAwaiter().GetResult();
            Assert.That(cancelEntered.Wait(5000), Is.True);
            var cancelTask = cancelHandle.CancelGoalAsync();
            SpinUntil(nodes, () => cancelTask.IsCompleted, "cancel response");
            var cancelResp = cancelTask.GetAwaiter().GetResult();
            Assert.That(cancelResp.ReturnCode, Is.EqualTo(ActionCancelErrorCode.None));
            Assert.That(cancelResp.GoalsCanceling, Does.Contain(cancelHandle.GoalId));

            var canceledResultTask = cancelHandle.GetResultAsync();
            SpinUntil(nodes, () => canceledResultTask.IsCompleted, "canceled result");
            Assert.That(canceledResultTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Canceled));
            releaseAbort.Set();

            // WaitForActionServer timeout on nonexistent action.
            var missingClient = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              "/ros2cs_action_missing_" + Guid.NewGuid().ToString("N"));
            Assert.That(missingClient.WaitForActionServer(TimeSpan.FromMilliseconds(200)), Is.False);
            var pendingOnDispose = missingClient.SendGoalAsync(new Fibonacci_Goal { Order = 1 });
            missingClient.Dispose();
            Assert.Throws<ObjectDisposedException>(() => pendingOnDispose.GetAwaiter().GetResult());
          }
        }
      }
      finally
      {
        if (Ros2cs.Ok())
        {
          Ros2cs.Shutdown();
        }
      }
    }

    private static void SpinUntil(List<INode> nodes, Func<bool> condition, string label)
    {
      var watch = Stopwatch.StartNew();
      while (!condition())
      {
        if (watch.ElapsedMilliseconds > SpinTimeoutMs)
        {
          Assert.Fail("Timed out waiting for " + label);
        }
        Ros2cs.SpinOnce(nodes, 0.05);
      }
    }
  }
}
