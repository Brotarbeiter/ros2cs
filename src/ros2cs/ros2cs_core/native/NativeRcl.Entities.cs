// Copyright 2019-2021 Robotec.ai
// Modifications Copyright (c) 2026 Jianbin Liu.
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

// Modifications by Jianbin Liu:
// - Split client, service, publisher, subscription, and wait-set rcl delegate bindings into NativeRcl.Entities.cs.

using System;
using System.Runtime.InteropServices;

namespace ROS2
{
  internal static partial class NativeRcl
  {
    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type names: friend test assemblies bind field signatures to these types.
    internal delegate rcl_client_t GetZeroInitiazizedClientType();
    internal static GetZeroInitiazizedClientType rcl_get_zero_initialized_client =
      LoadRclDelegate<GetZeroInitiazizedClientType>("rcl_get_zero_initialized_client");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ClientInitType(ref rcl_client_t client, ref rcl_node_t node, IntPtr type_support_ptr, string topic_name, IntPtr client_options);
    internal static ClientInitType rcl_client_init =
      LoadRclDelegate<ClientInitType>("rcl_client_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ClientFiniType(ref rcl_client_t client, ref rcl_node_t node);
    internal static ClientFiniType rcl_client_fini =
      LoadRclDelegate<ClientFiniType>("rcl_client_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SendRequestType(ref rcl_client_t client, IntPtr message, ref long sequence_number);
    internal static SendRequestType rcl_send_request =
      LoadRclDelegate<SendRequestType>("rcl_send_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type name: friend test assemblies bind field signatures to it.
    internal delegate int TakeResponceType(ref rcl_client_t client, ref rcl_rmw_request_id_t request_header, IntPtr ros_response);
    internal static TakeResponceType rcl_take_response =
      LoadRclDelegate<TakeResponceType>("rcl_take_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ServiceIsAvailableType(
      ref rcl_node_t node,
      ref rcl_client_t client,
      // rcl writes a C99 bool (1 byte); use I1 instead of the default 4-byte BOOL.
      [MarshalAs(UnmanagedType.I1)] ref bool is_available);
    internal static ServiceIsAvailableType rcl_service_server_is_available =
      LoadRclDelegate<ServiceIsAvailableType>("rcl_service_server_is_available");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type name: friend test assemblies bind field signatures to it.
    internal delegate rcl_service_t GetZeroInitiazizedServiceType();
    internal static GetZeroInitiazizedServiceType rcl_get_zero_initialized_service =
      LoadRclDelegate<GetZeroInitiazizedServiceType>("rcl_get_zero_initialized_service");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ServiceInitType(ref rcl_service_t service, ref rcl_node_t node, IntPtr type_support_ptr, string topic_name, IntPtr service_options);
    internal static ServiceInitType rcl_service_init =
      LoadRclDelegate<ServiceInitType>("rcl_service_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ServiceFiniType(ref rcl_service_t client, ref rcl_node_t node);
    internal static ServiceFiniType rcl_service_fini =
      LoadRclDelegate<ServiceFiniType>("rcl_service_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeRequestType(ref rcl_service_t service, ref rcl_rmw_request_id_t request_header, IntPtr message_handle);
    internal static TakeRequestType rcl_take_request =
      LoadRclDelegate<TakeRequestType>("rcl_take_request");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type name: friend test assemblies bind field signatures to it.
    internal delegate int SendResponceType(ref rcl_service_t service, ref rcl_rmw_request_id_t request_header, IntPtr response_info);
    internal static SendResponceType rcl_send_response =
      LoadRclDelegate<SendResponceType>("rcl_send_response");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type name: friend test assemblies bind field signatures to it.
    internal delegate rcl_publisher_t GetZeroInitiazizedPublisherType();
    internal static GetZeroInitiazizedPublisherType rcl_get_zero_initialized_publisher =
      LoadRclDelegate<GetZeroInitiazizedPublisherType>("rcl_get_zero_initialized_publisher");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int PublisherInitType(ref rcl_publisher_t publisher, ref rcl_node_t node, IntPtr type_support_ptr, string topic_name, IntPtr publisher_options);
    internal static PublisherInitType rcl_publisher_init =
      LoadRclDelegate<PublisherInitType>("rcl_publisher_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int PublisherFiniType(ref rcl_publisher_t publisher, ref rcl_node_t node);
    internal static PublisherFiniType rcl_publisher_fini =
      LoadRclDelegate<PublisherFiniType>("rcl_publisher_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int PublisherGetSubscriptionCountType(
      ref rcl_publisher_t publisher,
      ref UIntPtr subscription_count);
    internal static PublisherGetSubscriptionCountType rcl_publisher_get_subscription_count =
      LoadRclDelegate<PublisherGetSubscriptionCountType>("rcl_publisher_get_subscription_count");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int PublishType(ref rcl_publisher_t publisher, IntPtr message, IntPtr allocator);
    internal static PublishType rcl_publish =
      LoadRclDelegate<PublishType>("rcl_publish");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type name: friend test assemblies bind field signatures to it.
    internal delegate rcl_subscription_t GetZeroInitializedSubcriptionType();
    internal static GetZeroInitializedSubcriptionType rcl_get_zero_initialized_subscription =
      LoadRclDelegate<GetZeroInitializedSubcriptionType>("rcl_get_zero_initialized_subscription");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SubscriptionInitType(ref rcl_subscription_t subscription, ref rcl_node_t node, IntPtr type_support_ptr, string topic_name, IntPtr subscription_options);
    internal static SubscriptionInitType rcl_subscription_init =
      LoadRclDelegate<SubscriptionInitType>("rcl_subscription_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int SubscriptionFiniType(ref rcl_subscription_t subscription, ref rcl_node_t node);
    internal static SubscriptionFiniType rcl_subscription_fini =
      LoadRclDelegate<SubscriptionFiniType>("rcl_subscription_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    [return: MarshalAs(UnmanagedType.I1)]
    internal delegate bool SubscriptionIsValidType(ref rcl_subscription_t subscription);
    internal static SubscriptionIsValidType rcl_subscription_is_valid =
      LoadRclDelegate<SubscriptionIsValidType>("rcl_subscription_is_valid");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TakeType(ref rcl_subscription_t subscription, IntPtr message_handle, IntPtr message_info, IntPtr allocation);
    internal static TakeType rcl_take =
      LoadRclDelegate<TakeType>("rcl_take");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_wait_set_t GetZeroInitializedWaitSetType();
    internal static GetZeroInitializedWaitSetType rcl_get_zero_initialized_wait_set =
      LoadRclDelegate<GetZeroInitializedWaitSetType>("rcl_get_zero_initialized_wait_set");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors native size_t fields in rcl_wait_set_resize.
    internal delegate int WaitSetResizeType(
      ref rcl_wait_set_t wait_set,
      UIntPtr number_of_subscriptions,
      UIntPtr number_of_guard_conditions,
      UIntPtr number_of_timers,
      UIntPtr number_of_clients,
      UIntPtr number_of_services,
      UIntPtr number_of_events);
    internal static WaitSetResizeType rcl_wait_set_resize =
      LoadRclDelegate<WaitSetResizeType>("rcl_wait_set_resize");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors native size_t fields in rcl_wait_set_init.
    internal delegate int WaitSetInitType(
      ref rcl_wait_set_t wait_set,
      UIntPtr number_of_subscriptions,
      UIntPtr number_of_guard_conditions,
      UIntPtr number_of_timers,
      UIntPtr number_of_clients,
      UIntPtr number_of_services,
      UIntPtr number_of_events,
      ref rcl_context_t context,
      rcl_allocator_t allocator);
    internal static WaitSetInitType rcl_wait_set_init =
      LoadRclDelegate<WaitSetInitType>("rcl_wait_set_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Keep the historical misspelled delegate type name: friend test assemblies bind field signatures to it.
    internal delegate int WatiSetFiniType(ref rcl_wait_set_t wait_set);
    internal static WatiSetFiniType rcl_wait_set_fini =
      LoadRclDelegate<WatiSetFiniType>("rcl_wait_set_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int WaitSetClearType(ref rcl_wait_set_t wait_set);
    internal static WaitSetClearType rcl_wait_set_clear =
      LoadRclDelegate<WaitSetClearType>("rcl_wait_set_clear");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors the native size_t output index.
    internal delegate int WaitSetAddSubscriptionType(ref rcl_wait_set_t wait_set, ref rcl_subscription_t subscription, ref UIntPtr index);
    internal static WaitSetAddSubscriptionType rcl_wait_set_add_subscription =
      LoadRclDelegate<WaitSetAddSubscriptionType>("rcl_wait_set_add_subscription");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors the native size_t output index.
    internal delegate int WaitSetAddClientType(ref rcl_wait_set_t wait_set, ref rcl_client_t client, ref UIntPtr index);
    internal static WaitSetAddClientType rcl_wait_set_add_client =
      LoadRclDelegate<WaitSetAddClientType>("rcl_wait_set_add_client");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors the native size_t output index.
    internal delegate int WaitSetAddServiceType(ref rcl_wait_set_t wait_set, ref rcl_service_t service, ref UIntPtr index);
    internal static WaitSetAddServiceType rcl_wait_set_add_service =
      LoadRclDelegate<WaitSetAddServiceType>("rcl_wait_set_add_service");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors the native size_t output index.
    internal delegate int WaitSetAddGuardConditionType(
      ref rcl_wait_set_t wait_set,
      ref rcl_guard_condition_t guard_condition,
      ref UIntPtr index);
    internal static WaitSetAddGuardConditionType rcl_wait_set_add_guard_condition =
      LoadRclDelegate<WaitSetAddGuardConditionType>("rcl_wait_set_add_guard_condition");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int GuardConditionFiniType(ref rcl_guard_condition_t guard_condition);
    internal static GuardConditionFiniType rcl_guard_condition_fini =
      LoadRclDelegate<GuardConditionFiniType>("rcl_guard_condition_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int TriggerGuardConditionType(ref rcl_guard_condition_t guard_condition);
    internal static TriggerGuardConditionType rcl_trigger_guard_condition =
      LoadRclDelegate<TriggerGuardConditionType>("rcl_trigger_guard_condition");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int WaitType(ref rcl_wait_set_t wait_set, long timeout);
    internal static WaitType rcl_wait =
      LoadRclDelegate<WaitType>("rcl_wait");
  }
}
