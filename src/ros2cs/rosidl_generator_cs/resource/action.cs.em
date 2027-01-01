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
@# EmPy template for generating ROS 2 Action C# wrappers and descriptor.
@# Reuses msg.cs.em and srv.cs.em so UTF-8, array, ownership, and backend
@# preload behavior stay identical to regular messages and services.
@#######################################################################
@{
from rosidl_generator_c import idl_type_to_c
from rosidl_cmake import convert_camel_case_to_lower_case_underscore

action_class = action.namespaced_type.name
action_module = convert_camel_case_to_lower_case_underscore(action_class)
c_action_name = idl_type_to_c(action.namespaced_type)
action_native_lib = package_name + "_action_" + action_module + "__rosidl_typesupport_c"

goal_class = action.goal.structure.namespaced_type.name
result_class = action.result.structure.namespaced_type.name
feedback_class = action.feedback.structure.namespaced_type.name
sg_req_class = action.send_goal_service.request_message.structure.namespaced_type.name
sg_res_class = action.send_goal_service.response_message.structure.namespaced_type.name
gr_req_class = action.get_result_service.request_message.structure.namespaced_type.name
gr_res_class = action.get_result_service.response_message.structure.namespaced_type.name
fb_msg_class = action.feedback_message.structure.namespaced_type.name
}@
@[for derived_msg in (action.goal, action.result, action.feedback, action.feedback_message)]@
@{
TEMPLATE(
    'msg.cs.em',
    package_name=package_name, interface_path=interface_path,
    message=derived_msg, include_parts=include_parts,
    get_dotnet_type=get_dotnet_type, get_field_name=get_field_name,
    constant_value_to_dotnet=constant_value_to_dotnet,
    get_c_type=get_c_type, get_marshal_type=get_marshal_type,
    get_marshal_array_type=get_marshal_array_type,
    get_csbuild_tool=get_csbuild_tool,
    native_lib_name=action_native_lib
    )
}@

@[end for]@
@[for derived_srv in (action.send_goal_service, action.get_result_service)]@
@{
TEMPLATE(
    'srv.cs.em',
    package_name=package_name, interface_path=interface_path, service=derived_srv,
    message=derived_srv.request_message, include_parts=include_parts,
    get_dotnet_type=get_dotnet_type, get_field_name=get_field_name,
    constant_value_to_dotnet=constant_value_to_dotnet,
    get_c_type=get_c_type, get_marshal_type=get_marshal_type,
    get_marshal_array_type=get_marshal_array_type,
    get_csbuild_tool=get_csbuild_tool,
    native_lib_name=action_native_lib
    )
}@

@{
TEMPLATE(
    'srv.cs.em',
    package_name=package_name, interface_path=interface_path, service=derived_srv,
    message=derived_srv.response_message, include_parts=include_parts,
    get_dotnet_type=get_dotnet_type, get_field_name=get_field_name,
    constant_value_to_dotnet=constant_value_to_dotnet,
    get_c_type=get_c_type, get_marshal_type=get_marshal_type,
    get_marshal_array_type=get_marshal_array_type,
    get_csbuild_tool=get_csbuild_tool,
    native_lib_name=action_native_lib
    )
}@

@[end for]@
@[for ns in action.namespaced_type.namespaces]@
namespace @(ns)
{
@[end for]@
/// <summary>Generated action definition for @(package_name)/@(include_parts[1])/@(action_class).</summary>
public sealed class @(action_class) : ROS2.IActionDefinition<@(goal_class), @(result_class), @(feedback_class)>
{
  [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
  private delegate IntPtr NativeGetActionTypeSupportType();

  private static readonly DllLoadUtils dllLoadUtils;
  private static readonly NativeLibraryHandle message_library_typesupport;
  private static readonly NativeLibraryHandle message_library_generator;
  private static readonly NativeLibraryHandle message_library_intro;
  private static readonly NativeLibraryHandle native_library;
  private static readonly NativeGetActionTypeSupportType native_get_action_typesupport;

  static @(action_class)()
  {
    dllLoadUtils = DllLoadUtilsFactory.GetDllLoadUtils();
    message_library_typesupport = NativeLibraryHandle.LoadLibraryNoSuffix(dllLoadUtils, "@(package_name)__rosidl_typesupport_c");
    message_library_generator = NativeLibraryHandle.LoadLibraryNoSuffix(dllLoadUtils, "@(package_name)__rosidl_generator_c");
    message_library_intro = NativeLibraryHandle.LoadLibraryNoSuffix(dllLoadUtils, "@(package_name)__rosidl_typesupport_introspection_c");
    string nativeLibraryName = "@(action_native_lib)";
    native_library = NativeLibraryHandle.LoadLibrary(dllLoadUtils, nativeLibraryName);
    IntPtr symbol = dllLoadUtils.GetProcAddress(native_library.Handle, "@(c_action_name)_native_get_action_type_support");
    native_get_action_typesupport = (NativeGetActionTypeSupportType)Marshal.GetDelegateForFunctionPointer(
      symbol, typeof(NativeGetActionTypeSupportType));
  }

  /// <inheritdoc/>
  public IntPtr ActionTypeSupportHandle
  {
    get
    {
      global::ROS2.TypeSupportBackends.Prepare("@(package_name)");
      return native_get_action_typesupport();
    }
  }

  private static byte[] CopyUuid(byte[] source)
  {
    if (source == null || source.Length != 16)
    {
      throw new ArgumentException("ROS 2 action UUID must be exactly 16 bytes.", nameof(source));
    }
    byte[] copy = new byte[16];
    Buffer.BlockCopy(source, 0, copy, 0, 16);
    return copy;
  }

  private static void WriteUuid(byte[] destination, byte[] source)
  {
    if (destination == null || destination.Length != 16)
    {
      throw new InvalidOperationException("ROS 2 action UUID destination buffer must be 16 bytes.");
    }
    if (source == null || source.Length != 16)
    {
      throw new ArgumentException("ROS 2 action UUID must be exactly 16 bytes.", nameof(source));
    }
    Buffer.BlockCopy(source, 0, destination, 0, 16);
  }

  public Message CreateSendGoalRequest() => new @(sg_req_class)();

  public void WriteSendGoalRequest(Message request, byte[] goalId, @(goal_class) goal)
  {
    var typed = (@(sg_req_class))request;
    WriteUuid(typed.Goal_id.Uuid, goalId);
    // Borrow caller-owned payload for native serialization so disposing the envelope leaves goal intact.
    @(goal_class) owned = typed.Goal;
    @(goal_class) borrowed = goal ?? new @(goal_class)();
    typed.Goal = borrowed;
    try
    {
      typed.WriteNativeMessage();
    }
    finally
    {
      typed.Goal = owned;
      if (goal == null)
      {
        borrowed.Dispose();
      }
    }
  }

  public void ReadSendGoalRequest(Message request, out byte[] goalId, out @(goal_class) goal)
  {
    var typed = (@(sg_req_class))request;
    goalId = CopyUuid(typed.Goal_id.Uuid);
    // Transfer ownership out of the temporary envelope before the envelope is disposed.
    goal = typed.Goal;
    typed.Goal = null;
  }

  public Message CreateSendGoalResponse() => new @(sg_res_class)();

  public void WriteSendGoalResponse(Message response, bool accepted, int sec, uint nanosec)
  {
    var typed = (@(sg_res_class))response;
    typed.Accepted = accepted;
    typed.Stamp.Sec = sec;
    typed.Stamp.Nanosec = nanosec;
  }

  public void ReadSendGoalResponse(Message response, out bool accepted, out int sec, out uint nanosec)
  {
    var typed = (@(sg_res_class))response;
    accepted = typed.Accepted;
    sec = typed.Stamp.Sec;
    nanosec = typed.Stamp.Nanosec;
  }

  public Message CreateGetResultRequest() => new @(gr_req_class)();

  public void WriteGetResultRequest(Message request, byte[] goalId)
  {
    var typed = (@(gr_req_class))request;
    WriteUuid(typed.Goal_id.Uuid, goalId);
  }

  public void ReadGetResultRequest(Message request, out byte[] goalId)
  {
    var typed = (@(gr_req_class))request;
    goalId = CopyUuid(typed.Goal_id.Uuid);
  }

  public Message CreateGetResultResponse() => new @(gr_res_class)();

  public void WriteGetResultResponse(Message response, sbyte status, @(result_class) result)
  {
    var typed = (@(gr_res_class))response;
    typed.Status = status;
    // Borrow caller/server-owned result so repeated GetResult replies keep the cached instance alive.
    @(result_class) owned = typed.Result;
    @(result_class) borrowed = result ?? new @(result_class)();
    typed.Result = borrowed;
    try
    {
      typed.WriteNativeMessage();
    }
    finally
    {
      typed.Result = owned;
      if (result == null)
      {
        borrowed.Dispose();
      }
    }
  }

  public void ReadGetResultResponse(Message response, out sbyte status, out @(result_class) result)
  {
    var typed = (@(gr_res_class))response;
    status = typed.Status;
    // Transfer ownership out of the temporary envelope before the envelope is disposed.
    result = typed.Result;
    typed.Result = null;
  }

  public Message CreateFeedbackMessage() => new @(fb_msg_class)();

  public void WriteFeedbackMessage(Message message, byte[] goalId, @(feedback_class) feedback)
  {
    var typed = (@(fb_msg_class))message;
    WriteUuid(typed.Goal_id.Uuid, goalId);
    // Borrow caller-owned feedback so disposing the envelope leaves feedback intact.
    @(feedback_class) owned = typed.Feedback;
    @(feedback_class) borrowed = feedback ?? new @(feedback_class)();
    typed.Feedback = borrowed;
    try
    {
      typed.WriteNativeMessage();
    }
    finally
    {
      typed.Feedback = owned;
      if (feedback == null)
      {
        borrowed.Dispose();
      }
    }
  }

  public void ReadFeedbackMessage(Message message, out byte[] goalId, out @(feedback_class) feedback)
  {
    var typed = (@(fb_msg_class))message;
    goalId = CopyUuid(typed.Goal_id.Uuid);
    // Transfer ownership out of the temporary envelope before the envelope is disposed.
    feedback = typed.Feedback;
    typed.Feedback = null;
  }
}
@[for ns in reversed(action.namespaced_type.namespaces)]@
}  // namespace @(ns)
@[end for]@
