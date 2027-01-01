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
using System.Runtime.InteropServices;

namespace ROS2
{
  /// <summary>Managed mirror of rcl_action_client_t.</summary>
  [StructLayout(LayoutKind.Sequential)]
  public struct rcl_action_client_t
  {
    private IntPtr impl;
  }

  /// <summary>Managed mirror of rcl_action_server_t.</summary>
  [StructLayout(LayoutKind.Sequential)]
  public struct rcl_action_server_t
  {
    private IntPtr impl;
  }

  /// <summary>Return codes resolved from the active ROS 2 distro headers (2xxx on Humble/Jazzy, 4xxx on Lyrical).</summary>
  internal static class RclActionRet
  {
    internal const int Ok = 0;
    internal static readonly int ClientTakeFailed = NativeRclActions.rclcs_action_ret_client_take_failed();
    internal static readonly int ServerTakeFailed = NativeRclActions.rclcs_action_ret_server_take_failed();
  }

  /// <summary>Mirrors rcl_action_goal_event_t enum values.</summary>
  internal enum RclActionGoalEvent
  {
    Execute = 0,
    CancelGoal = 1,
    Succeed = 2,
    Abort = 3,
    Canceled = 4
  }

  internal struct ActionWaitSetCounts
  {
    internal ulong Subscriptions;
    internal ulong GuardConditions;
    internal ulong Timers;
    internal ulong Clients;
    internal ulong Services;
  }

  internal struct ActionClientReadyState
  {
    internal bool FeedbackReady;
    internal bool StatusReady;
    internal bool GoalResponseReady;
    internal bool CancelResponseReady;
    internal bool ResultResponseReady;
  }

  internal struct ActionServerReadyState
  {
    internal bool GoalRequestReady;
    internal bool CancelRequestReady;
    internal bool ResultRequestReady;
    internal bool GoalExpired;
  }
}
