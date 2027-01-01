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
// Native wrappers isolating opaque rcl_action options (480/488 B), readiness flags,
// status publication, goal expiration, and authoritative GoalInfo timestamps.

#include <rcl/time.h>
#include <rcl_action/action_client.h>
#include <rcl_action/action_server.h>
#include <rcl_action/goal_handle.h>
#include <rcl_action/types.h>
#include <rcl_action/wait.h>
#include <rcutils/allocator.h>
#include <rmw/qos_profiles.h>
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
void rclcs_action_free_buffer(void * buffer)
{
  free(buffer);
}

// Resolve distro-specific return codes at compile time (2103/2201 on Humble/Jazzy, 4103/4201 on Lyrical).
ROS2CS_ACTION_EXPORT
int rclcs_action_ret_client_take_failed(void)
{
  return (int)RCL_RET_ACTION_CLIENT_TAKE_FAILED;
}

ROS2CS_ACTION_EXPORT
int rclcs_action_ret_server_take_failed(void)
{
  return (int)RCL_RET_ACTION_SERVER_TAKE_FAILED;
}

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
  if (goal_service_qos != NULL) { options->goal_service_qos = *goal_service_qos; }
  if (result_service_qos != NULL) { options->result_service_qos = *result_service_qos; }
  if (cancel_service_qos != NULL) { options->cancel_service_qos = *cancel_service_qos; }
  if (feedback_topic_qos != NULL) { options->feedback_topic_qos = *feedback_topic_qos; }
  if (status_topic_qos != NULL) { options->status_topic_qos = *status_topic_qos; }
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
  if (goal_service_qos != NULL) { options->goal_service_qos = *goal_service_qos; }
  if (result_service_qos != NULL) { options->result_service_qos = *result_service_qos; }
  if (cancel_service_qos != NULL) { options->cancel_service_qos = *cancel_service_qos; }
  if (feedback_topic_qos != NULL) { options->feedback_topic_qos = *feedback_topic_qos; }
  if (status_topic_qos != NULL) { options->status_topic_qos = *status_topic_qos; }
  // rcl_action_server_init passes result_timeout directly to rcl_timer_init across Humble,
  // Jazzy, and Lyrical, which rejects negative periods with "timer period must be non-negative"
  // even though action_server.h documents negative values as never-expire. Keep non-negative
  // values only; ActionServer maps negative timeouts to a large safe duration and skips expiry.
  if (result_timeout_ns >= 0) { options->result_timeout.nanoseconds = result_timeout_ns; }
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
  bool fb = false, st = false, gr = false, cr = false, rr = false;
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
  bool gr = false, cr = false, rr = false, exp = false;
  rcl_ret_t ret = rcl_action_server_wait_set_get_entities_ready(
    wait_set, action_server, &gr, &cr, &rr, &exp);
  if (is_goal_request_ready != NULL) { *is_goal_request_ready = gr ? 1 : 0; }
  if (is_cancel_request_ready != NULL) { *is_cancel_request_ready = cr ? 1 : 0; }
  if (is_result_request_ready != NULL) { *is_result_request_ready = rr ? 1 : 0; }
  if (is_goal_expired != NULL) { *is_goal_expired = exp ? 1 : 0; }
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
  int32_t * out_stamp_sec,
  uint32_t * out_stamp_nanosec)
{
  rcl_action_goal_info_t info = rcl_action_get_zero_initialized_goal_info();
  if (goal_id != NULL)
  {
    memcpy(info.goal_id.uuid, goal_id, 16);
  }
  rcl_action_goal_handle_t * handle = rcl_action_accept_new_goal(action_server, &info);
  if (handle != NULL)
  {
    // Read back the authoritative timestamp assigned by rcl_action using the server clock.
    rcl_action_goal_info_t stored = rcl_action_get_zero_initialized_goal_info();
    if (rcl_action_goal_handle_get_info(handle, &stored) == RCL_RET_OK)
    {
      if (out_stamp_sec != NULL) { *out_stamp_sec = stored.stamp.sec; }
      if (out_stamp_nanosec != NULL) { *out_stamp_nanosec = stored.stamp.nanosec; }
    }
  }
  return handle;
}
