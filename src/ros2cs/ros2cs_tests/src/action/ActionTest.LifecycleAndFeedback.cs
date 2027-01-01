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
  public partial class ActionTest
  {
    [Test]
    public void ExpiredGoalIsReclaimedAfterResultTimeout()
    {
      if (!Ros2cs.Ok())
      {
        Ros2cs.Init();
      }
      try
      {
        string actionName = "/ros2cs_action_expire_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_exp_server_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_exp_client_" + Guid.NewGuid().ToString("N")))
        {
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle => handle.Succeed(new Fibonacci_Result { Sequence = new[] { 0, 1 } }),
            resultTimeout: TimeSpan.FromMilliseconds(200));

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var goalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 });
          SpinUntil(nodes, () => goalTask.IsCompleted, "expire test goal accepted");
          var goalHandle = goalTask.GetAwaiter().GetResult();
          var resultTask = goalHandle.GetResultAsync();
          SpinUntil(nodes, () => resultTask.IsCompleted, "expire test result");
          Assert.That(resultTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));

          // Pump executor past resultTimeout so rcl_action_expire_goals removes the terminal goal.
          var deadline = Stopwatch.StartNew();
          ActionGoalStatus statusAfterExpire = ActionGoalStatus.Succeeded;
          while (deadline.ElapsedMilliseconds < 5000)
          {
            Ros2cs.SpinOnce(nodes, 0.05);
            if (deadline.ElapsedMilliseconds < 350)
            {
              continue;
            }
            var probeTask = client.SendGetResultAsync(goalHandle.GoalId);
            SpinUntil(nodes, () => probeTask.IsCompleted, "expire probe result");
            statusAfterExpire = probeTask.GetAwaiter().GetResult().Status;
            if (statusAfterExpire == ActionGoalStatus.Unknown)
            {
              break;
            }
          }
          Assert.That(statusAfterExpire, Is.EqualTo(ActionGoalStatus.Unknown));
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

    [Test]
    public void AsyncExecuteAndUnfinishedCallbackAbortCleanly()
    {
      if (!Ros2cs.Ok())
      {
        Ros2cs.Init();
      }
      try
      {
        string actionName = "/ros2cs_action_async_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_async_server_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_async_client_" + Guid.NewGuid().ToString("N")))
        {
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            async handle =>
            {
              await Task.Delay(20).ConfigureAwait(false);
              if (handle.Goal.Order == 1)
              {
                throw new InvalidOperationException("expected async failure after await");
              }
              if (handle.Goal.Order == 2)
              {
                // Return without calling Succeed/Abort/Canceled; server must auto-abort.
                return;
              }
              handle.Succeed(new Fibonacci_Result { Sequence = new[] { 0, 1, 1 } });
            });

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var throwGoal = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 });
          SpinUntil(nodes, () => throwGoal.IsCompleted, "async throw goal accepted");
          var throwResult = throwGoal.GetAwaiter().GetResult().GetResultAsync();
          SpinUntil(nodes, () => throwResult.IsCompleted, "async throw result");
          Assert.That(throwResult.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Aborted));

          var unfinishedGoal = client.SendGoalAsync(new Fibonacci_Goal { Order = 2 });
          SpinUntil(nodes, () => unfinishedGoal.IsCompleted, "unfinished goal accepted");
          var unfinishedResult = unfinishedGoal.GetAwaiter().GetResult().GetResultAsync();
          SpinUntil(nodes, () => unfinishedResult.IsCompleted, "unfinished result");
          Assert.That(unfinishedResult.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Aborted));

          var okGoal = client.SendGoalAsync(new Fibonacci_Goal { Order = 3 });
          SpinUntil(nodes, () => okGoal.IsCompleted, "async ok goal accepted");
          var okResult = okGoal.GetAwaiter().GetResult().GetResultAsync();
          SpinUntil(nodes, () => okResult.IsCompleted, "async ok result");
          Assert.That(okResult.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));
          Assert.That(okResult.GetAwaiter().GetResult().Result.Sequence, Is.EqualTo(new[] { 0, 1, 1 }));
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

    [Test]
    public void FastCompletingGoalsPreserveFeedbackInWaitSetMode()
    {
      string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
      if (Ros2cs.Ok())
      {
        Ros2cs.Shutdown();
      }
      Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "waitset");
      try
      {
        Ros2cs.Init();
        string actionName = "/ros2cs_action_fastfb_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_fastfb_server_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_fastfb_client_" + Guid.NewGuid().ToString("N")))
        {
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            actionName,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle =>
            {
              for (int i = 1; i <= 3; i++)
              {
                using (var fb = new Fibonacci_Feedback { Sequence = new[] { i } })
                {
                  handle.PublishFeedback(fb);
                }
              }
              using (var res = new Fibonacci_Result { Sequence = new[] { 0, 1 } })
              {
                handle.Succeed(res);
              }
            });

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(actionName);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          const int goalCount = 150;
          int goalsWithZeroFeedback = 0;
          int totalFeedback = 0;
          for (int g = 0; g < goalCount; g++)
          {
            int countForGoal = 0;
            var goalTask = client.SendGoalAsync(
              new Fibonacci_Goal { Order = 3 },
              fb => Interlocked.Increment(ref countForGoal));
            SpinUntil(nodes, () => goalTask.IsCompleted, "fastfb goal " + g);
            var resultTask = goalTask.GetAwaiter().GetResult().GetResultAsync();
            SpinUntil(nodes, () => resultTask.IsCompleted, "fastfb result " + g);
            Assert.That(resultTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));
            // Allow any already-published DDS feedback packets for this goal to drain before moving on.
            Ros2cs.SpinOnce(nodes, 0.005);
            int observed = Volatile.Read(ref countForGoal);
            totalFeedback += observed;
            if (observed == 0)
            {
              goalsWithZeroFeedback++;
            }
          }
          Assert.That(goalsWithZeroFeedback, Is.EqualTo(0), $"Goals with zero feedback: {goalsWithZeroFeedback}/{goalCount}");
          Assert.That(totalFeedback, Is.EqualTo(goalCount * 3));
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
    public void InfiniteAndMaxResultTimeoutAcceptedWithoutOverflow()
    {
      if (!Ros2cs.Ok())
      {
        Ros2cs.Init();
      }
      try
      {
        string infiniteAction = "/ros2cs_action_inf_" + Guid.NewGuid().ToString("N");
        string maxAction = "/ros2cs_action_max_" + Guid.NewGuid().ToString("N");
        using (var serverNode = (IActionNode)Ros2cs.CreateNode("action_inf_server_" + Guid.NewGuid().ToString("N")))
        using (var clientNode = (IActionNode)Ros2cs.CreateNode("action_inf_client_" + Guid.NewGuid().ToString("N")))
        {
          // TimeSpan.MaxValue must saturate below Int64.MaxValue so rcl_timer_init / rcl_timer_reset
          // do not overflow (now + period) or throw OverflowException.
          var maxServer = serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            maxAction,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle => handle.Succeed(new Fibonacci_Result { Sequence = new[] { 1 } }),
            resultTimeout: TimeSpan.MaxValue);
          Assert.That(maxServer, Is.Not.Null);
          var maxClient = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(maxAction);

          // Timeout.InfiniteTimeSpan maps to a 100-year safe timer period and skips expiry so goals
          // are retained past Jazzy/Lyrical's 10 s default.
          serverNode.CreateActionServer<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
            infiniteAction,
            (id, goal) => ActionGoalResponse.AcceptAndExecute,
            handle => handle.Succeed(new Fibonacci_Result { Sequence = new[] { 0, 1 } }),
            resultTimeout: Timeout.InfiniteTimeSpan);

          var client = clientNode.CreateActionClient<Fibonacci, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(infiniteAction);
          var nodes = new List<INode> { serverNode, clientNode };
          Assert.That(maxClient.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);
          var maxGoalTask = maxClient.SendGoalAsync(new Fibonacci_Goal { Order = 1 });
          SpinUntil(nodes, () => maxGoalTask.IsCompleted, "max timeout goal");
          var maxResultTask = maxGoalTask.GetAwaiter().GetResult().GetResultAsync();
          SpinUntil(nodes, () => maxResultTask.IsCompleted, "max timeout result");
          Assert.That(maxResultTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));

          Assert.That(client.WaitForActionServer(TimeSpan.FromSeconds(10)), Is.True);

          var goalTask = client.SendGoalAsync(new Fibonacci_Goal { Order = 1 });
          SpinUntil(nodes, () => goalTask.IsCompleted, "infinite timeout goal");
          var goalHandle = goalTask.GetAwaiter().GetResult();
          var resultTask = goalHandle.GetResultAsync();
          SpinUntil(nodes, () => resultTask.IsCompleted, "infinite timeout result");
          Assert.That(resultTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));

          // Pump past Jazzy/Lyrical's 10 s default result_timeout (12 s total).
          var hold = Stopwatch.StartNew();
          while (hold.ElapsedMilliseconds < 12000)
          {
            Ros2cs.SpinOnce(nodes, 0.1);
          }

          var probeTask = client.SendGetResultAsync(goalHandle.GoalId);
          SpinUntil(nodes, () => probeTask.IsCompleted, "infinite timeout probe");
          Assert.That(probeTask.GetAwaiter().GetResult().Status, Is.EqualTo(ActionGoalStatus.Succeeded));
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
  }
}
