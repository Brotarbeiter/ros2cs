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

  /// <summary>Return codes defined in rcl_action/types.h (kept separate from RCLReturnEnum to avoid 2000/2001 collisions).</summary>
  internal static class RclActionRet
  {
    internal const int Ok = 0;
    internal const int Timeout = 2;
    internal const int NameInvalid = 2000;
    internal const int GoalAccepted = 2100;
    internal const int GoalRejected = 2101;
    internal const int ClientInvalid = 2102;
    internal const int ClientTakeFailed = 2103;
    internal const int ServerInvalid = 2200;
    internal const int ServerTakeFailed = 2201;
    internal const int GoalHandleInvalid = 2300;
    internal const int GoalEventInvalid = 2301;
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
