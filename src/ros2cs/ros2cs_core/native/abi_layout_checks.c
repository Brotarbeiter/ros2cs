// Copyright (c) 2026 Jianbin Liu.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Inspired by the compile-time ABI layout checks proposed in
// RobotecAI/ros2cs PR #73 (native/lyrical_abi_checks.c), generalized here
// across Humble, Jazzy, and Lyrical 64-bit builds (validated on x86_64 Linux and Windows).
//
// These assertions detect struct size and field offset drift between the
// active ROS 2 C headers and NativeTypes.cs. They do not replace semantic ABI
// validation or the ros2cs_abi_test_interfaces runtime checks.

#include <stddef.h>
#include <stdint.h>
#include <rcl/rcl.h>
#include <rcl/time.h>
#include <rcl_action/types.h>
#include <rcl_action/action_client.h>
#include <rcl_action/action_server.h>
#include <rmw/types.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define CHECK_SIZE(type, expected) \
  _Static_assert(sizeof(type) == (expected), #type " size differs from NativeTypes.cs")
#define CHECK_OFFSET(type, field, expected) \
  _Static_assert(offsetof(type, field) == (expected), #type "." #field " offset differs from NativeTypes.cs")
#else
#define ABI_CAT_IMPL(a, b) a##b
#define ABI_CAT(a, b) ABI_CAT_IMPL(a, b)
#define CHECK_SIZE(type, expected) \
  typedef char ABI_CAT(abi_size_, __LINE__)[(sizeof(type) == (expected)) ? 1 : -1]
#define CHECK_OFFSET(type, field, expected) \
  typedef char ABI_CAT(abi_offset_, __LINE__)[(offsetof(type, field) == (expected)) ? 1 : -1]
#endif

#if INTPTR_MAX == INT64_MAX
CHECK_SIZE(void *, 8);
CHECK_SIZE(size_t, 8);

// Interop structs passed directly across P/Invoke.
CHECK_SIZE(rcl_allocator_t, 40);
CHECK_OFFSET(rcl_allocator_t, allocate, 0);
CHECK_OFFSET(rcl_allocator_t, deallocate, 8);
CHECK_OFFSET(rcl_allocator_t, reallocate, 16);
CHECK_OFFSET(rcl_allocator_t, zero_allocate, 24);
CHECK_OFFSET(rcl_allocator_t, state, 32);

CHECK_SIZE(rcl_init_options_t, 8);
CHECK_OFFSET(rcl_init_options_t, impl, 0);

CHECK_SIZE(rcl_context_t, 24);
CHECK_OFFSET(rcl_context_t, global_arguments, 0);
CHECK_OFFSET(rcl_context_t, impl, 8);
CHECK_OFFSET(rcl_context_t, instance_id_storage, 16);

CHECK_SIZE(rcl_node_t, 16);
CHECK_OFFSET(rcl_node_t, context, 0);
CHECK_OFFSET(rcl_node_t, impl, 8);

CHECK_SIZE(rcl_guard_condition_t, 16);
CHECK_OFFSET(rcl_guard_condition_t, context, 0);
CHECK_OFFSET(rcl_guard_condition_t, impl, 8);

CHECK_SIZE(rcl_publisher_t, 8);
CHECK_OFFSET(rcl_publisher_t, impl, 0);

CHECK_SIZE(rcl_subscription_t, 8);
CHECK_OFFSET(rcl_subscription_t, impl, 0);

CHECK_SIZE(rcl_client_t, 8);
CHECK_OFFSET(rcl_client_t, impl, 0);

CHECK_SIZE(rcl_service_t, 8);
CHECK_OFFSET(rcl_service_t, impl, 0);

CHECK_SIZE(rmw_request_id_t, 24);
CHECK_OFFSET(rmw_request_id_t, writer_guid, 0);
CHECK_OFFSET(rmw_request_id_t, sequence_number, 16);

CHECK_SIZE(rcl_wait_set_t, 104);
CHECK_OFFSET(rcl_wait_set_t, subscriptions, 0);
CHECK_OFFSET(rcl_wait_set_t, size_of_subscriptions, 8);
CHECK_OFFSET(rcl_wait_set_t, guard_conditions, 16);
CHECK_OFFSET(rcl_wait_set_t, size_of_guard_conditions, 24);
CHECK_OFFSET(rcl_wait_set_t, timers, 32);
CHECK_OFFSET(rcl_wait_set_t, size_of_timers, 40);
CHECK_OFFSET(rcl_wait_set_t, clients, 48);
CHECK_OFFSET(rcl_wait_set_t, size_of_clients, 56);
CHECK_OFFSET(rcl_wait_set_t, services, 64);
CHECK_OFFSET(rcl_wait_set_t, size_of_services, 72);
CHECK_OFFSET(rcl_wait_set_t, events, 80);
CHECK_OFFSET(rcl_wait_set_t, size_of_events, 88);
CHECK_OFFSET(rcl_wait_set_t, impl, 96);

CHECK_SIZE(rcl_action_client_t, 8);
CHECK_OFFSET(rcl_action_client_t, impl, 0);

CHECK_SIZE(rcl_action_server_t, 8);
CHECK_OFFSET(rcl_action_server_t, impl, 0);

CHECK_SIZE(rcl_action_goal_info_t, 24);
CHECK_OFFSET(rcl_action_goal_info_t, goal_id, 0);
CHECK_OFFSET(rcl_action_goal_info_t, stamp, 16);

CHECK_SIZE(rcl_action_goal_state_t, 1);
CHECK_SIZE(rcl_action_goal_event_t, 4);

// Documentation-only mirrors (runtime ownership uses opaque IntPtr wrappers);
// kept here as a conservative guard against unexpected upstream struct layout changes.
CHECK_SIZE(rcl_arguments_t, 8);
CHECK_OFFSET(rcl_arguments_t, impl, 0);

CHECK_SIZE(rcl_clock_t, 80);
CHECK_OFFSET(rcl_clock_t, type, 0);
CHECK_OFFSET(rcl_clock_t, jump_callbacks, 8);
CHECK_OFFSET(rcl_clock_t, num_jump_callbacks, 16);
CHECK_OFFSET(rcl_clock_t, get_now, 24);
CHECK_OFFSET(rcl_clock_t, data, 32);
CHECK_OFFSET(rcl_clock_t, allocator, 40);
#endif
