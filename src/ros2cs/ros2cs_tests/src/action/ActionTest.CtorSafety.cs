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
using NUnit.Framework;
using ROS2;
using example_interfaces.action;

namespace ROS2Test
{
  public partial class ActionTest
  {
    private sealed class ThrowingActionDefinition
      : IActionDefinition<Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>
    {
      public ThrowingActionDefinition() => throw new InvalidOperationException("Simulated action init failure");
      public IntPtr ActionTypeSupportHandle => IntPtr.Zero;
      public Message CreateSendGoalRequest() => throw new NotSupportedException();
      public void WriteSendGoalRequest(Message request, byte[] goalId, Fibonacci_Goal goal) => throw new NotSupportedException();
      public void ReadSendGoalRequest(Message request, out byte[] goalId, out Fibonacci_Goal goal) => throw new NotSupportedException();
      public Message CreateSendGoalResponse() => throw new NotSupportedException();
      public void WriteSendGoalResponse(Message response, bool accepted, int sec, uint nanosec) => throw new NotSupportedException();
      public void ReadSendGoalResponse(Message response, out bool accepted, out int sec, out uint nanosec) => throw new NotSupportedException();
      public Message CreateGetResultRequest() => throw new NotSupportedException();
      public void WriteGetResultRequest(Message request, byte[] goalId) => throw new NotSupportedException();
      public void ReadGetResultRequest(Message request, out byte[] goalId) => throw new NotSupportedException();
      public Message CreateGetResultResponse() => throw new NotSupportedException();
      public void WriteGetResultResponse(Message response, sbyte status, Fibonacci_Result result) => throw new NotSupportedException();
      public void ReadGetResultResponse(Message response, out sbyte status, out Fibonacci_Result result) => throw new NotSupportedException();
      public Message CreateFeedbackMessage() => throw new NotSupportedException();
      public void WriteFeedbackMessage(Message message, byte[] goalId, Fibonacci_Feedback feedback) => throw new NotSupportedException();
      public void ReadFeedbackMessage(Message message, out byte[] goalId, out Fibonacci_Feedback feedback) => throw new NotSupportedException();
    }

    [Test]
    public void ThrowingActionDefinitionConstructorFinalizerIsSafe()
    {
      if (!Ros2cs.Ok()) { Ros2cs.Init(); }
      try
      {
        using (var node = (IActionNode)Ros2cs.CreateNode("action_ctor_fail_" + Guid.NewGuid().ToString("N")))
        {
          // Activator.CreateInstance<TAction>() wraps constructor failures in TargetInvocationException.
          var serverEx = Assert.Throws<System.Reflection.TargetInvocationException>(() =>
            node.CreateActionServer<ThrowingActionDefinition, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              "/ros2cs_action_ctor_fail_srv", null, _ => { }));
          Assert.That(serverEx.InnerException, Is.TypeOf<InvalidOperationException>());
          var clientEx = Assert.Throws<System.Reflection.TargetInvocationException>(() =>
            node.CreateActionClient<ThrowingActionDefinition, Fibonacci_Goal, Fibonacci_Result, Fibonacci_Feedback>(
              "/ros2cs_action_ctor_fail_cli"));
          Assert.That(clientEx.InnerException, Is.TypeOf<InvalidOperationException>());
          GC.Collect();
          GC.WaitForPendingFinalizers();
          GC.Collect();
        }
      }
      finally { if (Ros2cs.Ok()) { Ros2cs.Shutdown(); } }
    }
  }
}
