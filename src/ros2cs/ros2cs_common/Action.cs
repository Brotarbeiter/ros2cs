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

namespace ROS2
{
  /// <summary>
  /// Metadata and strongly-typed message adapters implemented by generated ROS 2 action classes.
  /// </summary>
  /// <remarks>
  /// Lives in <c>ros2cs_common</c> so generated interface assemblies do not depend on
  /// <c>ros2cs_core</c>, and keeps <c>ros2cs_core</c> free of direct dependencies on
  /// <c>action_msgs</c>, <c>builtin_interfaces</c>, or <c>unique_identifier_msgs</c>.
  /// </remarks>
  public interface IActionDefinition<TGoal, TResult, TFeedback>
    where TGoal : Message, new()
    where TResult : Message, new()
    where TFeedback : Message, new()
  {
    /// <summary>Borrowed process-stable <c>rosidl_action_type_support_t *</c> handle.</summary>
    IntPtr ActionTypeSupportHandle { get; }

    /// <summary>Create an empty generated SendGoal request wrapper owned by the caller.</summary>
    Message CreateSendGoalRequest();

    /// <summary>Populate a SendGoal request with raw 16-byte UUID and goal payload.</summary>
    void WriteSendGoalRequest(Message request, byte[] goalId, TGoal goal);

    /// <summary>Extract raw 16-byte UUID and goal payload from a SendGoal request.</summary>
    void ReadSendGoalRequest(Message request, out byte[] goalId, out TGoal goal);

    /// <summary>Create an empty generated SendGoal response wrapper owned by the caller.</summary>
    Message CreateSendGoalResponse();

    /// <summary>Populate a SendGoal response with acceptance flag and timestamp.</summary>
    void WriteSendGoalResponse(Message response, bool accepted, int sec, uint nanosec);

    /// <summary>Extract acceptance flag and timestamp from a SendGoal response.</summary>
    void ReadSendGoalResponse(Message response, out bool accepted, out int sec, out uint nanosec);

    /// <summary>Create an empty generated GetResult request wrapper owned by the caller.</summary>
    Message CreateGetResultRequest();

    /// <summary>Populate a GetResult request with raw 16-byte UUID.</summary>
    void WriteGetResultRequest(Message request, byte[] goalId);

    /// <summary>Extract raw 16-byte UUID from a GetResult request.</summary>
    void ReadGetResultRequest(Message request, out byte[] goalId);

    /// <summary>Create an empty generated GetResult response wrapper owned by the caller.</summary>
    Message CreateGetResultResponse();

    /// <summary>Populate a GetResult response with goal status code and result payload.</summary>
    void WriteGetResultResponse(Message response, sbyte status, TResult result);

    /// <summary>Extract goal status code and result payload from a GetResult response.</summary>
    void ReadGetResultResponse(Message response, out sbyte status, out TResult result);

    /// <summary>Create an empty generated FeedbackMessage wrapper owned by the caller.</summary>
    Message CreateFeedbackMessage();

    /// <summary>Populate a FeedbackMessage with raw 16-byte UUID and feedback payload.</summary>
    void WriteFeedbackMessage(Message message, byte[] goalId, TFeedback feedback);

    /// <summary>Extract raw 16-byte UUID and feedback payload from a FeedbackMessage.</summary>
    void ReadFeedbackMessage(Message message, out byte[] goalId, out TFeedback feedback);
  }
}  // namespace ROS2
