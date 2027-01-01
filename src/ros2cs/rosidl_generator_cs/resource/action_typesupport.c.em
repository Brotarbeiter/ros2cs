@#######################################################################
@# Copyright (c) 2026 Jianbin Liu.
@#
@# Licensed under the Apache License, Version 2.0 (the "License");
@# you may not use this file except in compliance with the License.
@# You may obtain a copy of the License at
@#
@#    http://www.apache.org/licenses/LICENSE-2.0
@#
@# Unless required by applicable law or agreed to in writing, software
@# distributed under the License is distributed on an "AS IS" BASIS,
@# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
@# See the License for the specific language governing permissions and
@# limitations under the License.
@#
@# EmPy template for generating ROS 2 Action typesupport entrypoints.
@#######################################################################
@{
from rosidl_generator_c import idl_type_to_c
action_name = action.namespaced_type.name
c_action_name = idl_type_to_c(action.namespaced_type)
action_header = "/".join(include_parts) + ".h"
}@
@[for derived_msg in (action.goal, action.result, action.feedback, action.feedback_message)]@
@{
TEMPLATE(
    'msg_typesupport.c.em',
    package_name=package_name, interface_path=interface_path,
    message=derived_msg, include_parts=include_parts)
}@

@[end for]@
@[for derived_srv in (action.send_goal_service, action.get_result_service)]@
@{
TEMPLATE(
    'srv_typesupport.c.em',
    package_name=package_name, interface_path=interface_path, service=derived_srv,
    message=derived_srv.request_message, include_parts=include_parts)
}@

@{
TEMPLATE(
    'srv_typesupport.c.em',
    package_name=package_name, interface_path=interface_path, service=derived_srv,
    message=derived_srv.response_message, include_parts=include_parts)
}@

@[end for]@
#include <rosidl_runtime_c/action_type_support_struct.h>
#include <rosidl_runtime_c/visibility_control.h>
#include <@(action_header)>

ROSIDL_GENERATOR_C_EXPORT
void * @(c_action_name)_native_get_action_type_support()
{
  // ROSIDL_GET_ACTION_TYPE_SUPPORT returns a process-stable handle owned by rosidl/rmw.
  return (void *)ROSIDL_GET_ACTION_TYPE_SUPPORT(@(package_name), @(action_name));
}
