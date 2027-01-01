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
  /// <summary>
  /// Lazily loads <c>rcl_action</c> and <c>ros2cs_native</c> action entrypoints so workloads that do not use actions
  /// incur no extra native library load cost.
  /// </summary>
  internal static class NativeRclActions
  {
    private static class Libraries
    {
      internal static readonly DllLoadUtils Loader = NativeRos2csLibrary.DllLoadUtils;
      private static readonly NativeLibraryHandle RclActionHandle =
        NativeLibraryHandle.LoadLibraryNoSuffix(Loader, "rcl_action");
      internal static readonly IntPtr RclAction = RclActionHandle.Handle;
      internal static readonly IntPtr Ros2csNative = NativeRos2csLibrary.Ptr;
    }

    private static T LoadAction<T>(string symbol) =>
      (T)(object)Marshal.GetDelegateForFunctionPointer(
        Libraries.Loader.GetProcAddress(Libraries.RclAction, symbol), typeof(T));

    private static T LoadBridge<T>(string symbol) =>
      (T)(object)Marshal.GetDelegateForFunctionPointer(
        Libraries.Loader.GetProcAddress(Libraries.Ros2csNative, symbol), typeof(T));

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_action_client_t GetZeroClientType();
    internal static readonly GetZeroClientType rcl_action_get_zero_initialized_client =
      LoadAction<GetZeroClientType>("rcl_action_get_zero_initialized_client");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ClientInitType(ref rcl_action_client_t client, ref rcl_node_t node, IntPtr ts, string name, IntPtr options);
    internal static readonly ClientInitType rcl_action_client_init = LoadAction<ClientInitType>("rcl_action_client_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ClientFiniType(ref rcl_action_client_t client, ref rcl_node_t node);
    internal static readonly ClientFiniType rcl_action_client_fini = LoadAction<ClientFiniType>("rcl_action_client_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ServerIsAvailableType(ref rcl_node_t node, ref rcl_action_client_t client, [MarshalAs(UnmanagedType.I1)] out bool available);
    internal static readonly ServerIsAvailableType rcl_action_server_is_available = LoadAction<ServerIsAvailableType>("rcl_action_server_is_available");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendGoalRequestType(ref rcl_action_client_t client, IntPtr req, out long seq);
    internal static readonly SendGoalRequestType rcl_action_send_goal_request = LoadAction<SendGoalRequestType>("rcl_action_send_goal_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeGoalResponseType(ref rcl_action_client_t client, ref rcl_rmw_request_id_t header, IntPtr resp);
    internal static readonly TakeGoalResponseType rcl_action_take_goal_response = LoadAction<TakeGoalResponseType>("rcl_action_take_goal_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeFeedbackType(ref rcl_action_client_t client, IntPtr fb);
    internal static readonly TakeFeedbackType rcl_action_take_feedback = LoadAction<TakeFeedbackType>("rcl_action_take_feedback");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendResultRequestType(ref rcl_action_client_t client, IntPtr req, out long seq);
    internal static readonly SendResultRequestType rcl_action_send_result_request = LoadAction<SendResultRequestType>("rcl_action_send_result_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeResultResponseType(ref rcl_action_client_t client, ref rcl_rmw_request_id_t header, IntPtr resp);
    internal static readonly TakeResultResponseType rcl_action_take_result_response = LoadAction<TakeResultResponseType>("rcl_action_take_result_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_action_server_t GetZeroServerType();
    internal static readonly GetZeroServerType rcl_action_get_zero_initialized_server =
      LoadAction<GetZeroServerType>("rcl_action_get_zero_initialized_server");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ServerInitType(ref rcl_action_server_t server, ref rcl_node_t node, IntPtr clock, IntPtr ts, string name, IntPtr options);
    internal static readonly ServerInitType rcl_action_server_init = LoadAction<ServerInitType>("rcl_action_server_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ServerFiniType(ref rcl_action_server_t server, ref rcl_node_t node);
    internal static readonly ServerFiniType rcl_action_server_fini = LoadAction<ServerFiniType>("rcl_action_server_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeGoalRequestType(ref rcl_action_server_t server, ref rcl_rmw_request_id_t header, IntPtr req);
    internal static readonly TakeGoalRequestType rcl_action_take_goal_request = LoadAction<TakeGoalRequestType>("rcl_action_take_goal_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendGoalResponseType(ref rcl_action_server_t server, ref rcl_rmw_request_id_t header, IntPtr resp);
    internal static readonly SendGoalResponseType rcl_action_send_goal_response = LoadAction<SendGoalResponseType>("rcl_action_send_goal_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int PublishFeedbackType(ref rcl_action_server_t server, IntPtr fb);
    internal static readonly PublishFeedbackType rcl_action_publish_feedback = LoadAction<PublishFeedbackType>("rcl_action_publish_feedback");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeResultRequestType(ref rcl_action_server_t server, ref rcl_rmw_request_id_t header, IntPtr req);
    internal static readonly TakeResultRequestType rcl_action_take_result_request = LoadAction<TakeResultRequestType>("rcl_action_take_result_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendResultResponseType(ref rcl_action_server_t server, ref rcl_rmw_request_id_t header, IntPtr resp);
    internal static readonly SendResultResponseType rcl_action_send_result_response = LoadAction<SendResultResponseType>("rcl_action_send_result_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int UpdateGoalStateType(IntPtr goalHandle, int goalEvent);
    internal static readonly UpdateGoalStateType rcl_action_update_goal_state = LoadAction<UpdateGoalStateType>("rcl_action_update_goal_state");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int GetGoalStatusType(IntPtr goalHandle, out sbyte status);
    internal static readonly GetGoalStatusType rcl_action_goal_handle_get_status = LoadAction<GetGoalStatusType>("rcl_action_goal_handle_get_status");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int WaitSetGetNumEntitiesClientType(ref rcl_action_client_t client, out UIntPtr sub, out UIntPtr guard, out UIntPtr timer, out UIntPtr cli, out UIntPtr srv);
    internal static readonly WaitSetGetNumEntitiesClientType rcl_action_client_wait_set_get_num_entities =
      LoadAction<WaitSetGetNumEntitiesClientType>("rcl_action_client_wait_set_get_num_entities");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int WaitSetGetNumEntitiesServerType(ref rcl_action_server_t server, out UIntPtr sub, out UIntPtr guard, out UIntPtr timer, out UIntPtr cli, out UIntPtr srv);
    internal static readonly WaitSetGetNumEntitiesServerType rcl_action_server_wait_set_get_num_entities =
      LoadAction<WaitSetGetNumEntitiesServerType>("rcl_action_server_wait_set_get_num_entities");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int WaitSetAddClientType(ref rcl_wait_set_t ws, ref rcl_action_client_t client, out UIntPtr cliIdx, out UIntPtr subIdx);
    internal static readonly WaitSetAddClientType rcl_action_wait_set_add_action_client =
      LoadAction<WaitSetAddClientType>("rcl_action_wait_set_add_action_client");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int WaitSetAddServerType(ref rcl_wait_set_t ws, ref rcl_action_server_t server, out UIntPtr srvIdx);
    internal static readonly WaitSetAddServerType rcl_action_wait_set_add_action_server =
      LoadAction<WaitSetAddServerType>("rcl_action_wait_set_add_action_server");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate IntPtr CreateClientOptionsType(IntPtr g, IntPtr r, IntPtr c, IntPtr f, IntPtr s);
    internal static readonly CreateClientOptionsType rclcs_action_client_create_options = LoadBridge<CreateClientOptionsType>("rclcs_action_client_create_options");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate void DisposeOptionsType(IntPtr options);
    internal static readonly DisposeOptionsType rclcs_action_client_dispose_options = LoadBridge<DisposeOptionsType>("rclcs_action_client_dispose_options");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate IntPtr CreateServerOptionsType(IntPtr g, IntPtr r, IntPtr c, IntPtr f, IntPtr s, long resultTimeoutNs);
    internal static readonly CreateServerOptionsType rclcs_action_server_create_options = LoadBridge<CreateServerOptionsType>("rclcs_action_server_create_options");

    internal static readonly DisposeOptionsType rclcs_action_server_dispose_options = LoadBridge<DisposeOptionsType>("rclcs_action_server_dispose_options");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int GetClientReadyType(ref rcl_wait_set_t ws, ref rcl_action_client_t client, out byte fb, out byte st, out byte gr, out byte cr, out byte rr);
    internal static readonly GetClientReadyType rclcs_action_client_get_entities_ready = LoadBridge<GetClientReadyType>("rclcs_action_client_get_entities_ready");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int GetServerReadyType(ref rcl_wait_set_t ws, ref rcl_action_server_t server, out byte gr, out byte cr, out byte rr, out byte exp);
    internal static readonly GetServerReadyType rclcs_action_server_get_entities_ready = LoadBridge<GetServerReadyType>("rclcs_action_server_get_entities_ready");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendCancelReqType(ref rcl_action_client_t client, byte[] goalId, int sec, uint nanosec, out long seq);
    internal static readonly SendCancelReqType rclcs_action_send_cancel_request = LoadBridge<SendCancelReqType>("rclcs_action_send_cancel_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int NotifyGoalDoneType(ref rcl_action_server_t server);
    internal static readonly NotifyGoalDoneType rcl_action_notify_goal_done = LoadAction<NotifyGoalDoneType>("rcl_action_notify_goal_done");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate void FreeBufferType(IntPtr buffer);
    internal static readonly FreeBufferType rclcs_action_free_buffer = LoadBridge<FreeBufferType>("rclcs_action_free_buffer");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int GetReturnCodeType();
    internal static readonly GetReturnCodeType rclcs_action_ret_client_take_failed = LoadBridge<GetReturnCodeType>("rclcs_action_ret_client_take_failed");
    internal static readonly GetReturnCodeType rclcs_action_ret_server_take_failed = LoadBridge<GetReturnCodeType>("rclcs_action_ret_server_take_failed");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeCancelRespType(ref rcl_action_client_t client, ref rcl_rmw_request_id_t header, out sbyte returnCode, out IntPtr outGoalIds, out IntPtr outStampsSec, out IntPtr outStampsNanosec, out UIntPtr outCount);
    internal static readonly TakeCancelRespType rclcs_action_take_cancel_response = LoadBridge<TakeCancelRespType>("rclcs_action_take_cancel_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeStatusType(ref rcl_action_client_t client, out IntPtr outGoalIds, out IntPtr outStatuses, out UIntPtr outCount);
    internal static readonly TakeStatusType rclcs_action_take_status = LoadBridge<TakeStatusType>("rclcs_action_take_status");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int PublishStatusType(ref rcl_action_server_t server);
    internal static readonly PublishStatusType rclcs_action_publish_status = LoadBridge<PublishStatusType>("rclcs_action_publish_status");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeCancelReqType(ref rcl_action_server_t server, ref rcl_rmw_request_id_t header, byte[] outGoalId, out int sec, out uint nanosec);
    internal static readonly TakeCancelReqType rclcs_action_take_cancel_request = LoadBridge<TakeCancelReqType>("rclcs_action_take_cancel_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ProcessCancelReqType(ref rcl_action_server_t server, byte[] goalId, int sec, uint nanosec, out sbyte returnCode, out IntPtr outGoalIds, out IntPtr outStampsSec, out IntPtr outStampsNanosec, out UIntPtr outCount);
    internal static readonly ProcessCancelReqType rclcs_action_process_cancel_request = LoadBridge<ProcessCancelReqType>("rclcs_action_process_cancel_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendCancelRespType(ref rcl_action_server_t server, ref rcl_rmw_request_id_t header, sbyte returnCode, byte[] goalIds, int[] stampsSec, uint[] stampsNanosec, UIntPtr goalCount);
    internal static readonly SendCancelRespType rclcs_action_send_cancel_response = LoadBridge<SendCancelRespType>("rclcs_action_send_cancel_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ExpireGoalsType(ref rcl_action_server_t server, byte[] outGoalIds, UIntPtr maxGoals, out UIntPtr numExpired);
    internal static readonly ExpireGoalsType rclcs_action_expire_goals = LoadBridge<ExpireGoalsType>("rclcs_action_expire_goals");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate IntPtr AcceptNewGoalType(ref rcl_action_server_t server, byte[] goalId, out int outSec, out uint outNanosec);
    internal static readonly AcceptNewGoalType rclcs_action_accept_new_goal = LoadBridge<AcceptNewGoalType>("rclcs_action_accept_new_goal");
  }
}
