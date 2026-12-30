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
// - Retained native library handles while rcl delegates are in use.
// - Exposed rcl_init_options_fini for native lifecycle tests.
// - Corrected bool and argv marshalling for rcl ABI compatibility.
// - Isolated shared library handles in NativeRclLibraries so partial files initialize order-independently.

using System;
using System.Runtime.InteropServices;

namespace ROS2
{
  /// <summary>
  /// An internal class to manage all (unmodified) native calls to rcl and rcutils.
  /// </summary>
  internal static partial class NativeRcl
  {
    /// <summary>
    /// Holds loaded native handles in a dedicated static holder so CLR type initialization
    /// guarantees handles exist before any static delegate field in any partial file runs.
    /// </summary>
    private static class NativeRclLibraries
    {
      internal static readonly DllLoadUtils DllLoadUtils = DllLoadUtilsFactory.GetDllLoadUtils();
      // Keep library handles alive for the lifetime of all delegates created from their symbols.
      private static readonly NativeLibraryHandle RclHandle = NativeLibraryHandle.LoadLibraryNoSuffix(DllLoadUtils, "rcl");
      private static readonly NativeLibraryHandle RcUtilsHandle = NativeLibraryHandle.LoadLibraryNoSuffix(DllLoadUtils, "rcutils");
      internal static readonly IntPtr Rcl = RclHandle.Handle;
      internal static readonly IntPtr RcUtils = RcUtilsHandle.Handle;
    }

    private static T LoadRclDelegate<T>(string symbol)
    {
      return (T)(object)Marshal.GetDelegateForFunctionPointer(
        NativeRclLibraries.DllLoadUtils.GetProcAddress(NativeRclLibraries.Rcl, symbol),
        typeof(T));
    }

    private static T LoadRcUtilsDelegate<T>(string symbol)
    {
      return (T)(object)Marshal.GetDelegateForFunctionPointer(
        NativeRclLibraries.DllLoadUtils.GetProcAddress(NativeRclLibraries.RcUtils, symbol),
        typeof(T));
    }

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_context_t GetZeroInitializedContextType();
    internal static GetZeroInitializedContextType rcl_get_zero_initialized_context =
      LoadRclDelegate<GetZeroInitializedContextType>("rcl_get_zero_initialized_context");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_init_options_t GetZeroInitializedInitOptionsType();
    internal static GetZeroInitializedInitOptionsType rcl_get_zero_initialized_init_options =
      LoadRclDelegate<GetZeroInitializedInitOptionsType>("rcl_get_zero_initialized_init_options");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int InitOptionsInitType(ref rcl_init_options_t init_options, rcl_allocator_t allocator);
    internal static InitOptionsInitType rcl_init_options_init =
      LoadRclDelegate<InitOptionsInitType>("rcl_init_options_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int InitOptionsFiniType(ref rcl_init_options_t init_options);
    internal static InitOptionsFiniType rcl_init_options_fini =
      LoadRclDelegate<InitOptionsFiniType>("rcl_init_options_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ShutdownType(ref rcl_context_t context);
    internal static ShutdownType rcl_shutdown =
      LoadRclDelegate<ShutdownType>("rcl_shutdown");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    [return: MarshalAs(UnmanagedType.I1)]
    internal delegate bool ContextIsValidType(ref rcl_context_t context);
    internal static ContextIsValidType rcl_context_is_valid =
      LoadRclDelegate<ContextIsValidType>("rcl_context_is_valid");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int InitType(int argc, [In] string[] argv, ref rcl_init_options_t option, ref rcl_context_t context);
    internal static InitType rcl_init =
      LoadRclDelegate<InitType>("rcl_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int ContextFiniType(ref rcl_context_t context);
    internal static ContextFiniType rcl_context_fini =
      LoadRclDelegate<ContextFiniType>("rcl_context_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_node_t GetZeroInitializedNodeType();
    internal static GetZeroInitializedNodeType rcl_get_zero_initialized_node =
      LoadRclDelegate<GetZeroInitializedNodeType>("rcl_get_zero_initialized_node");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int NodeInitType(ref rcl_node_t node, string name, string node_namespace, ref rcl_context_t context, IntPtr default_options);
    internal static NodeInitType rcl_node_init =
      LoadRclDelegate<NodeInitType>("rcl_node_init");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int NodeFiniType(ref rcl_node_t node);
    internal static NodeFiniType rcl_node_fini =
      LoadRclDelegate<NodeFiniType>("rcl_node_fini");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate IntPtr NodeGetNameType(ref rcl_node_t node);
    internal static NodeGetNameType rcl_node_get_name =
      LoadRclDelegate<NodeGetNameType>("rcl_node_get_name");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate IntPtr NodeGetNamespaceType(ref rcl_node_t node);
    internal static NodeGetNamespaceType rcl_node_get_namespace =
      LoadRclDelegate<NodeGetNamespaceType>("rcl_node_get_namespace");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors the native size_t output count.
    internal delegate int CountPublishersType(ref rcl_node_t node, string topic_name, ref UIntPtr count);
    internal static CountPublishersType rcl_count_publishers =
      LoadRclDelegate<CountPublishersType>("rcl_count_publishers");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // UIntPtr mirrors the native size_t output count.
    internal delegate int CountSubscribersType(ref rcl_node_t node, string topic_name, ref UIntPtr count);
    internal static CountSubscribersType rcl_count_subscribers =
      LoadRclDelegate<CountSubscribersType>("rcl_count_subscribers");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    // Clock is heap-allocated by rclcs_ros_clock_create; managed code only holds the opaque pointer.
    internal delegate int RclClockGetNow(IntPtr ros_clock, ref long query_now);
    internal static RclClockGetNow rcl_clock_get_now =
      LoadRclDelegate<RclClockGetNow>("rcl_clock_get_now");

    // rcutils

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate rcl_allocator_t RclGetDefaultAllocatorType();
    internal static RclGetDefaultAllocatorType rcutils_get_default_allocator =
      LoadRcUtilsDelegate<RclGetDefaultAllocatorType>("rcutils_get_default_allocator");

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate void ResetErrorType();
    // rcl error state is implemented in rcutils; keep the managed field name for legacy callers.
    internal static ResetErrorType rcl_reset_error =
      LoadRcUtilsDelegate<ResetErrorType>("rcutils_reset_error");
  }
}
