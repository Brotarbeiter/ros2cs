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
//
// Dynamic-capacity CancelGoal and GoalStatusArray marshaling so single ROS
// messages are never silently truncated. Returned heap buffers are released via
// rclcs_action_free_buffer.

#include <action_msgs/msg/goal_status_array.h>
#include <action_msgs/srv/cancel_goal.h>
#include <rcl_action/action_client.h>
#include <rcl_action/action_server.h>
#include <rcl_action/types.h>
#include <rcutils/allocator.h>
#include <rmw/types.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define ROS2CS_ACTION_EXPORT __declspec(dllexport)
#else
#define ROS2CS_ACTION_EXPORT __attribute__((visibility("default")))
#endif

static void write_goal_info_arrays(
  const action_msgs__msg__GoalInfo * items,
  size_t count,
  uint8_t * out_goal_ids,
  int32_t * out_stamps_sec,
  uint32_t * out_stamps_nanosec)
{
  for (size_t i = 0; i < count; ++i)
  {
    memcpy(out_goal_ids + (i * 16), items[i].goal_id.uuid, 16);
    out_stamps_sec[i] = items[i].stamp.sec;
    out_stamps_nanosec[i] = items[i].stamp.nanosec;
  }
}

ROS2CS_ACTION_EXPORT
int rclcs_action_send_cancel_request(
  const rcl_action_client_t * action_client,
  const uint8_t * goal_id,
  int32_t stamp_sec,
  uint32_t stamp_nanosec,
  int64_t * sequence_number)
{
  rcl_action_cancel_request_t req = rcl_action_get_zero_initialized_cancel_request();
  if (goal_id != NULL)
  {
    memcpy(req.goal_info.goal_id.uuid, goal_id, 16);
  }
  req.goal_info.stamp.sec = stamp_sec;
  req.goal_info.stamp.nanosec = stamp_nanosec;
  return (int)rcl_action_send_cancel_request(action_client, &req, sequence_number);
}

ROS2CS_ACTION_EXPORT
int rclcs_action_take_cancel_response(
  const rcl_action_client_t * action_client,
  rmw_request_id_t * response_header,
  int8_t * return_code,
  uint8_t ** out_goal_ids,
  int32_t ** out_stamps_sec,
  uint32_t ** out_stamps_nanosec,
  size_t * out_count)
{
  *out_goal_ids = NULL;
  *out_stamps_sec = NULL;
  *out_stamps_nanosec = NULL;
  *out_count = 0;

  action_msgs__srv__CancelGoal_Response resp;
  if (!action_msgs__srv__CancelGoal_Response__init(&resp))
  {
    return (int)RCL_RET_BAD_ALLOC;
  }
  rcl_ret_t ret = rcl_action_take_cancel_response(action_client, response_header, &resp);
  if (ret == RCL_RET_OK)
  {
    if (return_code != NULL) { *return_code = resp.return_code; }
    size_t count = resp.goals_canceling.size;
    if (count > 0)
    {
      uint8_t * ids = (uint8_t *)malloc(count * 16);
      int32_t * secs = (int32_t *)malloc(count * sizeof(int32_t));
      uint32_t * nsecs = (uint32_t *)malloc(count * sizeof(uint32_t));
      if (ids == NULL || secs == NULL || nsecs == NULL)
      {
        free(ids);
        free(secs);
        free(nsecs);
        action_msgs__srv__CancelGoal_Response__fini(&resp);
        return (int)RCL_RET_BAD_ALLOC;
      }
      write_goal_info_arrays(resp.goals_canceling.data, count, ids, secs, nsecs);
      *out_goal_ids = ids;
      *out_stamps_sec = secs;
      *out_stamps_nanosec = nsecs;
      *out_count = count;
    }
  }
  action_msgs__srv__CancelGoal_Response__fini(&resp);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_take_status(
  const rcl_action_client_t * action_client,
  uint8_t ** out_goal_ids,
  int8_t ** out_statuses,
  size_t * out_count)
{
  *out_goal_ids = NULL;
  *out_statuses = NULL;
  *out_count = 0;

  action_msgs__msg__GoalStatusArray status_array;
  if (!action_msgs__msg__GoalStatusArray__init(&status_array))
  {
    return (int)RCL_RET_BAD_ALLOC;
  }
  rcl_ret_t ret = rcl_action_take_status(action_client, &status_array);
  if (ret == RCL_RET_OK)
  {
    size_t count = status_array.status_list.size;
    if (count > 0)
    {
      uint8_t * ids = (uint8_t *)malloc(count * 16);
      int8_t * statuses = (int8_t *)malloc(count * sizeof(int8_t));
      if (ids == NULL || statuses == NULL)
      {
        free(ids);
        free(statuses);
        action_msgs__msg__GoalStatusArray__fini(&status_array);
        return (int)RCL_RET_BAD_ALLOC;
      }
      for (size_t i = 0; i < count; ++i)
      {
        memcpy(ids + (i * 16), status_array.status_list.data[i].goal_info.goal_id.uuid, 16);
        statuses[i] = status_array.status_list.data[i].status;
      }
      *out_goal_ids = ids;
      *out_statuses = statuses;
      *out_count = count;
    }
  }
  action_msgs__msg__GoalStatusArray__fini(&status_array);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_take_cancel_request(
  const rcl_action_server_t * action_server,
  rmw_request_id_t * request_header,
  uint8_t * out_goal_id,
  int32_t * out_stamp_sec,
  uint32_t * out_stamp_nanosec)
{
  rcl_action_cancel_request_t req = rcl_action_get_zero_initialized_cancel_request();
  rcl_ret_t ret = rcl_action_take_cancel_request(action_server, request_header, &req);
  if (ret == RCL_RET_OK)
  {
    if (out_goal_id != NULL) { memcpy(out_goal_id, req.goal_info.goal_id.uuid, 16); }
    if (out_stamp_sec != NULL) { *out_stamp_sec = req.goal_info.stamp.sec; }
    if (out_stamp_nanosec != NULL) { *out_stamp_nanosec = req.goal_info.stamp.nanosec; }
  }
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_process_cancel_request(
  const rcl_action_server_t * action_server,
  const uint8_t * goal_id,
  int32_t stamp_sec,
  uint32_t stamp_nanosec,
  int8_t * return_code,
  uint8_t ** out_goal_ids,
  int32_t ** out_stamps_sec,
  uint32_t ** out_stamps_nanosec,
  size_t * out_count)
{
  *out_goal_ids = NULL;
  *out_stamps_sec = NULL;
  *out_stamps_nanosec = NULL;
  *out_count = 0;

  rcl_action_cancel_request_t req = rcl_action_get_zero_initialized_cancel_request();
  if (goal_id != NULL)
  {
    memcpy(req.goal_info.goal_id.uuid, goal_id, 16);
  }
  req.goal_info.stamp.sec = stamp_sec;
  req.goal_info.stamp.nanosec = stamp_nanosec;

  rcl_action_cancel_response_t resp = rcl_action_get_zero_initialized_cancel_response();
  rcl_ret_t ret = rcl_action_process_cancel_request(action_server, &req, &resp);
  if (ret == RCL_RET_OK)
  {
    if (return_code != NULL) { *return_code = resp.msg.return_code; }
    size_t count = resp.msg.goals_canceling.size;
    if (count > 0)
    {
      uint8_t * ids = (uint8_t *)malloc(count * 16);
      int32_t * secs = (int32_t *)malloc(count * sizeof(int32_t));
      uint32_t * nsecs = (uint32_t *)malloc(count * sizeof(uint32_t));
      if (ids == NULL || secs == NULL || nsecs == NULL)
      {
        free(ids);
        free(secs);
        free(nsecs);
        (void)rcl_action_cancel_response_fini(&resp);
        return (int)RCL_RET_BAD_ALLOC;
      }
      write_goal_info_arrays(resp.msg.goals_canceling.data, count, ids, secs, nsecs);
      *out_goal_ids = ids;
      *out_stamps_sec = secs;
      *out_stamps_nanosec = nsecs;
      *out_count = count;
    }
  }
  (void)rcl_action_cancel_response_fini(&resp);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_send_cancel_response(
  const rcl_action_server_t * action_server,
  rmw_request_id_t * response_header,
  int8_t return_code,
  const uint8_t * goal_ids,
  const int32_t * stamps_sec,
  const uint32_t * stamps_nanosec,
  size_t goal_count)
{
  rcl_action_cancel_response_t resp = rcl_action_get_zero_initialized_cancel_response();
  rcl_ret_t ret = rcl_action_cancel_response_init(&resp, goal_count, rcutils_get_default_allocator());
  if (ret != RCL_RET_OK)
  {
    return (int)ret;
  }
  resp.msg.return_code = return_code;
  for (size_t i = 0; i < goal_count; ++i)
  {
    memcpy(resp.msg.goals_canceling.data[i].goal_id.uuid, goal_ids + (i * 16), 16);
    if (stamps_sec != NULL) { resp.msg.goals_canceling.data[i].stamp.sec = stamps_sec[i]; }
    if (stamps_nanosec != NULL) { resp.msg.goals_canceling.data[i].stamp.nanosec = stamps_nanosec[i]; }
  }
  ret = rcl_action_send_cancel_response(action_server, response_header, &resp.msg);
  (void)rcl_action_cancel_response_fini(&resp);
  return (int)ret;
}
