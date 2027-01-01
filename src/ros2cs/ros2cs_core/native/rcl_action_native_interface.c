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
// Native wrappers isolating opaque rcl_action options (480/488 B) and
// action_msgs CancelGoal / GoalStatusArray marshaling from ros2cs_core.

#include <action_msgs/msg/goal_status_array.h>
#include <action_msgs/srv/cancel_goal.h>
#include <rcl/time.h>
#include <rcl_action/action_client.h>
#include <rcl_action/action_server.h>
#include <rcl_action/goal_handle.h>
#include <rcl_action/types.h>
#include <rcl_action/wait.h>
#include <rcutils/allocator.h>
#include <rmw/qos_profiles.h>
#include <rmw/types.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define ROS2CS_ACTION_EXPORT __declspec(dllexport)
#else
#define ROS2CS_ACTION_EXPORT __attribute__((visibility("default")))
#endif

ROS2CS_ACTION_EXPORT
rcl_action_client_options_t * rclcs_action_client_create_options(
  const rmw_qos_profile_t * goal_service_qos,
  const rmw_qos_profile_t * result_service_qos,
  const rmw_qos_profile_t * cancel_service_qos,
  const rmw_qos_profile_t * feedback_topic_qos,
  const rmw_qos_profile_t * status_topic_qos)
{
  rcl_action_client_options_t * options =
    (rcl_action_client_options_t *)malloc(sizeof(rcl_action_client_options_t));
  if (options == NULL)
  {
    return NULL;
  }
  *options = rcl_action_client_get_default_options();
  if (goal_service_qos != NULL)
  {
    options->goal_service_qos = *goal_service_qos;
  }
  if (result_service_qos != NULL)
  {
    options->result_service_qos = *result_service_qos;
  }
  if (cancel_service_qos != NULL)
  {
    options->cancel_service_qos = *cancel_service_qos;
  }
  if (feedback_topic_qos != NULL)
  {
    options->feedback_topic_qos = *feedback_topic_qos;
  }
  if (status_topic_qos != NULL)
  {
    options->status_topic_qos = *status_topic_qos;
  }
  return options;
}

ROS2CS_ACTION_EXPORT
void rclcs_action_client_dispose_options(rcl_action_client_options_t * options)
{
  free(options);
}

ROS2CS_ACTION_EXPORT
rcl_action_server_options_t * rclcs_action_server_create_options(
  const rmw_qos_profile_t * goal_service_qos,
  const rmw_qos_profile_t * result_service_qos,
  const rmw_qos_profile_t * cancel_service_qos,
  const rmw_qos_profile_t * feedback_topic_qos,
  const rmw_qos_profile_t * status_topic_qos,
  int64_t result_timeout_ns)
{
  rcl_action_server_options_t * options =
    (rcl_action_server_options_t *)malloc(sizeof(rcl_action_server_options_t));
  if (options == NULL)
  {
    return NULL;
  }
  *options = rcl_action_server_get_default_options();
  if (goal_service_qos != NULL)
  {
    options->goal_service_qos = *goal_service_qos;
  }
  if (result_service_qos != NULL)
  {
    options->result_service_qos = *result_service_qos;
  }
  if (cancel_service_qos != NULL)
  {
    options->cancel_service_qos = *cancel_service_qos;
  }
  if (feedback_topic_qos != NULL)
  {
    options->feedback_topic_qos = *feedback_topic_qos;
  }
  if (status_topic_qos != NULL)
  {
    options->status_topic_qos = *status_topic_qos;
  }
  if (result_timeout_ns >= 0)
  {
    options->result_timeout.nanoseconds = result_timeout_ns;
  }
  return options;
}

ROS2CS_ACTION_EXPORT
void rclcs_action_server_dispose_options(rcl_action_server_options_t * options)
{
  free(options);
}

ROS2CS_ACTION_EXPORT
int rclcs_action_client_get_entities_ready(
  const rcl_wait_set_t * wait_set,
  const rcl_action_client_t * action_client,
  uint8_t * is_feedback_ready,
  uint8_t * is_status_ready,
  uint8_t * is_goal_response_ready,
  uint8_t * is_cancel_response_ready,
  uint8_t * is_result_response_ready)
{
  bool fb = false;
  bool st = false;
  bool gr = false;
  bool cr = false;
  bool rr = false;
  rcl_ret_t ret = rcl_action_client_wait_set_get_entities_ready(
    wait_set, action_client, &fb, &st, &gr, &cr, &rr);
  if (is_feedback_ready != NULL) { *is_feedback_ready = fb ? 1 : 0; }
  if (is_status_ready != NULL) { *is_status_ready = st ? 1 : 0; }
  if (is_goal_response_ready != NULL) { *is_goal_response_ready = gr ? 1 : 0; }
  if (is_cancel_response_ready != NULL) { *is_cancel_response_ready = cr ? 1 : 0; }
  if (is_result_response_ready != NULL) { *is_result_response_ready = rr ? 1 : 0; }
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_server_get_entities_ready(
  const rcl_wait_set_t * wait_set,
  const rcl_action_server_t * action_server,
  uint8_t * is_goal_request_ready,
  uint8_t * is_cancel_request_ready,
  uint8_t * is_result_request_ready,
  uint8_t * is_goal_expired)
{
  bool gr = false;
  bool cr = false;
  bool rr = false;
  bool exp = false;
  rcl_ret_t ret = rcl_action_server_wait_set_get_entities_ready(
    wait_set, action_server, &gr, &cr, &rr, &exp);
  if (is_goal_request_ready != NULL) { *is_goal_request_ready = gr ? 1 : 0; }
  if (is_cancel_request_ready != NULL) { *is_cancel_request_ready = cr ? 1 : 0; }
  if (is_result_request_ready != NULL) { *is_result_request_ready = rr ? 1 : 0; }
  if (is_goal_expired != NULL) { *is_goal_expired = exp ? 1 : 0; }
  return (int)ret;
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
  uint8_t * out_goal_ids,
  size_t max_goals,
  size_t * out_total_goals)
{
  action_msgs__srv__CancelGoal_Response resp;
  if (!action_msgs__srv__CancelGoal_Response__init(&resp))
  {
    return (int)RCL_RET_BAD_ALLOC;
  }
  rcl_ret_t ret = rcl_action_take_cancel_response(action_client, response_header, &resp);
  if (ret == RCL_RET_OK)
  {
    if (return_code != NULL)
    {
      *return_code = resp.return_code;
    }
    size_t count = resp.goals_canceling.size;
    if (out_total_goals != NULL)
    {
      *out_total_goals = count;
    }
    if (out_goal_ids != NULL && max_goals > 0)
    {
      size_t copy_count = count < max_goals ? count : max_goals;
      for (size_t i = 0; i < copy_count; ++i)
      {
        memcpy(out_goal_ids + (i * 16), resp.goals_canceling.data[i].goal_id.uuid, 16);
      }
    }
  }
  action_msgs__srv__CancelGoal_Response__fini(&resp);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_take_status(
  const rcl_action_client_t * action_client,
  uint8_t * out_goal_ids,
  int8_t * out_statuses,
  size_t max_entries,
  size_t * out_total_entries)
{
  action_msgs__msg__GoalStatusArray status_array;
  if (!action_msgs__msg__GoalStatusArray__init(&status_array))
  {
    return (int)RCL_RET_BAD_ALLOC;
  }
  rcl_ret_t ret = rcl_action_take_status(action_client, &status_array);
  if (ret == RCL_RET_OK)
  {
    size_t count = status_array.status_list.size;
    if (out_total_entries != NULL)
    {
      *out_total_entries = count;
    }
    size_t copy_count = count < max_entries ? count : max_entries;
    for (size_t i = 0; i < copy_count; ++i)
    {
      if (out_goal_ids != NULL)
      {
        memcpy(out_goal_ids + (i * 16), status_array.status_list.data[i].goal_info.goal_id.uuid, 16);
      }
      if (out_statuses != NULL)
      {
        out_statuses[i] = status_array.status_list.data[i].status;
      }
    }
  }
  action_msgs__msg__GoalStatusArray__fini(&status_array);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_publish_status(const rcl_action_server_t * action_server)
{
  rcl_action_goal_status_array_t status_array = rcl_action_get_zero_initialized_goal_status_array();
  rcl_ret_t ret = rcl_action_get_goal_status_array(action_server, &status_array);
  if (ret != RCL_RET_OK)
  {
    return (int)ret;
  }
  ret = rcl_action_publish_status(action_server, &status_array.msg);
  rcl_ret_t fini_ret = rcl_action_goal_status_array_fini(&status_array);
  return (int)(ret != RCL_RET_OK ? ret : fini_ret);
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
    if (out_goal_id != NULL)
    {
      memcpy(out_goal_id, req.goal_info.goal_id.uuid, 16);
    }
    if (out_stamp_sec != NULL)
    {
      *out_stamp_sec = req.goal_info.stamp.sec;
    }
    if (out_stamp_nanosec != NULL)
    {
      *out_stamp_nanosec = req.goal_info.stamp.nanosec;
    }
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
  uint8_t * out_goal_ids,
  size_t max_goals,
  size_t * out_total_goals)
{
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
    if (return_code != NULL)
    {
      *return_code = resp.msg.return_code;
    }
    size_t count = resp.msg.goals_canceling.size;
    if (out_total_goals != NULL)
    {
      *out_total_goals = count;
    }
    size_t copy_count = count < max_goals ? count : max_goals;
    for (size_t i = 0; i < copy_count; ++i)
    {
      if (out_goal_ids != NULL)
      {
        memcpy(out_goal_ids + (i * 16), resp.msg.goals_canceling.data[i].goal_id.uuid, 16);
      }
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
  }
  ret = rcl_action_send_cancel_response(action_server, response_header, &resp.msg);
  (void)rcl_action_cancel_response_fini(&resp);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_expire_goals(
  const rcl_action_server_t * action_server,
  uint8_t * out_goal_ids,
  size_t max_goals,
  size_t * out_num_expired)
{
  rcl_action_goal_info_t * infos = NULL;
  if (max_goals > 0)
  {
    infos = (rcl_action_goal_info_t *)calloc(max_goals, sizeof(rcl_action_goal_info_t));
    if (infos == NULL)
    {
      return (int)RCL_RET_BAD_ALLOC;
    }
  }
  size_t num_expired = 0;
  rcl_ret_t ret = rcl_action_expire_goals(action_server, infos, max_goals, &num_expired);
  if (out_num_expired != NULL)
  {
    *out_num_expired = num_expired;
  }
  if (ret == RCL_RET_OK && out_goal_ids != NULL && infos != NULL)
  {
    size_t copy_count = num_expired < max_goals ? num_expired : max_goals;
    for (size_t i = 0; i < copy_count; ++i)
    {
      memcpy(out_goal_ids + (i * 16), infos[i].goal_id.uuid, 16);
    }
  }
  free(infos);
  return (int)ret;
}

ROS2CS_ACTION_EXPORT
rcl_action_goal_handle_t * rclcs_action_accept_new_goal(
  rcl_action_server_t * action_server,
  const uint8_t * goal_id,
  int32_t stamp_sec,
  uint32_t stamp_nanosec)
{
  rcl_action_goal_info_t info = rcl_action_get_zero_initialized_goal_info();
  if (goal_id != NULL)
  {
    memcpy(info.goal_id.uuid, goal_id, 16);
  }
  info.stamp.sec = stamp_sec;
  info.stamp.nanosec = stamp_nanosec;
  return rcl_action_accept_new_goal(action_server, &info);
}
