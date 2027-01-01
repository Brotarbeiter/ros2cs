# Copyright (c) 2026 Jianbin Liu.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Builds one shared native typesupport library per ROS 2 action interface
# (<package>_action_<module>__<typesupport>_native), sharing its generated
# struct marshaling objects across typesupports.

set(_generated_action_c_structs_target "")
if(_generated_action_c_files)
  set(_generated_action_c_structs_target "${PROJECT_NAME}__cs_action_structs")
  add_library(${_generated_action_c_structs_target} OBJECT
    ${_generated_action_c_files}
  )
  set_target_properties(
    ${_generated_action_c_structs_target}
    PROPERTIES
    COMPILE_FLAGS             "${_extension_compile_flags}"
    POSITION_INDEPENDENT_CODE ON
  )
  target_include_directories(${_generated_action_c_structs_target}
    PUBLIC
    ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_c
    ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cs
  )
  _rosidl_generator_cs_target_dependencies(${_generated_action_c_structs_target}
    "rosidl_generator_c"
    "rosidl_typesupport_c"
    "rosidl_typesupport_interface"
  )
  foreach(_pkg_name ${rosidl_generate_interfaces_DEPENDENCY_PACKAGE_NAMES})
    _rosidl_generator_cs_target_dependencies(${_generated_action_c_structs_target}
      ${_pkg_name}
    )
  endforeach()
  add_dependencies(${_generated_action_c_structs_target}
    "${rosidl_generate_interfaces_TARGET}${_target_suffix}"
  )
  if(TARGET ${PROJECT_NAME}__rosidl_generator_c)
    add_dependencies(${_generated_action_c_structs_target}
      ${PROJECT_NAME}__rosidl_generator_c
    )
  endif()
endif()

list(LENGTH _generated_action_c_ts_files _generated_action_c_ts_count)
if(_generated_action_c_ts_count GREATER 0)
  math(EXPR _generated_action_c_ts_last_index "${_generated_action_c_ts_count} - 1")
  foreach(_file_index RANGE 0 ${_generated_action_c_ts_last_index})
    list(GET _generated_action_c_ts_files ${_file_index} _generated_action_c_ts_file)
    list(GET _type_support_by_generated_action_c_files ${_file_index} _typesupport_impl)
    get_filename_component(_full_folder "${_generated_action_c_ts_file}" DIRECTORY)
    get_filename_component(_package_folder "${_full_folder}" DIRECTORY)
    get_filename_component(_package_name "${_package_folder}" NAME)
    get_filename_component(_parent_folder "${_full_folder}" NAME)
    get_filename_component(_base_action_name "${_generated_action_c_ts_file}" NAME_WE)
    string(REGEX REPLACE "\\.ep\\..*$" "" _module_name "${_base_action_name}")

    set(_runtime_name "${_package_name}_action_${_module_name}__${_typesupport_impl}")
    set(_target_name "${PROJECT_NAME}__cs_action_ts_${_file_index}")

    add_library(${_target_name} SHARED
      "${_generated_action_c_ts_file}"
      $<TARGET_OBJECTS:${_generated_action_c_structs_target}>
    )

    set(_destination_dir "${_output_path}/${_parent_folder}")
    set_target_properties(
      ${_target_name}
      PROPERTIES
      COMPILE_FLAGS                           "${_extension_compile_flags}"
      OUTPUT_NAME                             "${_runtime_name}_native"
      RUNTIME_OUTPUT_DIRECTORY                ${_destination_dir}
      RUNTIME_OUTPUT_DIRECTORY_DEBUG          ${_destination_dir}
      RUNTIME_OUTPUT_DIRECTORY_RELEASE        ${_destination_dir}
      RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO ${_destination_dir}
      RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL     ${_destination_dir}
      LIBRARY_OUTPUT_DIRECTORY                ${_destination_dir}
      LIBRARY_OUTPUT_DIRECTORY_DEBUG          ${_destination_dir}
      LIBRARY_OUTPUT_DIRECTORY_RELEASE        ${_destination_dir}
      LIBRARY_OUTPUT_DIRECTORY_RELWITHDEBINFO ${_destination_dir}
      LIBRARY_OUTPUT_DIRECTORY_MINSIZEREL     ${_destination_dir}
    )

    target_link_libraries(${_target_name}
      ${PROJECT_NAME}__${_typesupport_impl}
      ${_extension_link_flags}
      ${PROJECT_NAME}__rosidl_generator_c
    )

    if(${rosidl_cmake_VERSION} VERSION_GREATER 2.5.0)
      rosidl_get_typesupport_target(c_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_c")
      target_link_libraries(${_target_name} "${c_typesupport_target}")
    else()
      rosidl_target_interfaces(${_target_name} ${PROJECT_NAME} rosidl_typesupport_c)
    endif()

    target_include_directories(${_target_name}
      PUBLIC
      ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_c
      ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cs
    )

    _rosidl_generator_cs_target_dependencies(${_target_name}
      "rosidl_generator_c"
      "rosidl_generator_cs"
      "rosidl_typesupport_c"
      "rosidl_typesupport_interface"
    )

    foreach(_pkg_name ${rosidl_generate_interfaces_DEPENDENCY_PACKAGE_NAMES})
      _rosidl_generator_cs_target_dependencies(${_target_name}
        ${_pkg_name}
      )
    endforeach()

    add_dependencies(${_target_name}
      ${rosidl_generate_interfaces_TARGET}__${_typesupport_impl}
      "${rosidl_generate_interfaces_TARGET}${_target_suffix}"
    )

    if(NOT rosidl_generate_interfaces_SKIP_INSTALL)
      install(TARGETS ${_target_name}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
      )
    endif()
  endforeach()
endif()
