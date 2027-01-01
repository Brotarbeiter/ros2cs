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
@# EmPy template for generating ROS 2 Action struct marshaling C helpers.
@#######################################################################
@[for derived_msg in (action.goal, action.result, action.feedback, action.feedback_message)]@
@{
TEMPLATE(
    'msg.c.em',
    package_name=package_name, interface_path=interface_path,
    message=derived_msg, include_parts=include_parts,
    get_c_type=get_c_type, get_primitive_sequence_name=get_primitive_sequence_name)
}@

@[end for]@
@[for derived_srv in (action.send_goal_service, action.get_result_service)]@
@{
TEMPLATE(
    'srv.c.em',
    package_name=package_name, interface_path=interface_path, service=derived_srv,
    message=derived_srv.request_message, include_parts=include_parts,
    get_c_type=get_c_type, get_primitive_sequence_name=get_primitive_sequence_name)
}@

@{
TEMPLATE(
    'srv.c.em',
    package_name=package_name, interface_path=interface_path, service=derived_srv,
    message=derived_srv.response_message, include_parts=include_parts,
    get_c_type=get_c_type, get_primitive_sequence_name=get_primitive_sequence_name)
}@

@[end for]@
