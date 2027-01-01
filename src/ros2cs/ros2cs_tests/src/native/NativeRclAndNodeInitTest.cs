// Copyright 2019 Dyno Robotics (by Samuel Lindgren samuel@dynorobotics.se)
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
// - Fixed native test helper option ownership so allocated options are released by teardown.
// - Asserted native option-dispose return codes for wrappers that expose rcl fini.
// - Split RCL and node initialization fixtures from NativeMethodsTest.cs into src/native/.

using NUnit.Framework;
using System;
using System.Reflection;
using System.Runtime.InteropServices;
using ROS2.Test;

namespace ROS2.TestNativeMethods
{
    [TestFixture]
    public class RCLInitialize
    {
        public static void InitRcl(ref rcl_context_t context)
        {
            NativeRcl.rcl_reset_error();
            rcl_init_options_t init_options = NativeRcl.rcl_get_zero_initialized_init_options();
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            var ret = (RCLReturnEnum)NativeRcl.rcl_init_options_init(ref init_options, allocator);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));

            context = NativeRcl.rcl_get_zero_initialized_context();

            ret = (RCLReturnEnum)NativeRcl.rcl_init(0, null, ref init_options, ref context);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
            ret = (RCLReturnEnum)NativeRcl.rcl_init_options_fini(ref init_options);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
            Assert.That(NativeRcl.rcl_context_is_valid(ref context), Is.True);
        }

        public static void ShutdownRcl(ref rcl_context_t context)
        {
            var ret = (RCLReturnEnum)NativeRcl.rcl_shutdown(ref context);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));

            ret = (RCLReturnEnum)NativeRcl.rcl_context_fini(ref context);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
        }

        [Test]
        public void InitShutdownFinalize()
        {
            rcl_context_t context = new rcl_context_t();
            InitRcl(ref context);
            ShutdownRcl(ref context);
        }

        [Test]
        public void NativeInterfaceInitShutdownFinalize()
        {
            rcl_context_t context = NativeRcl.rcl_get_zero_initialized_context();
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();

            TestUtils.AssertRetOk(NativeRclInterface.rclcs_init(ref context, allocator));
            Assert.That(NativeRcl.rcl_context_is_valid(ref context), Is.True);
            ShutdownRcl(ref context);
        }
    }

    [TestFixture]
    public class RCL
    {
        [Test]
        public void GetZeroInitializedContext()
        {
            rcl_context_t context = NativeRcl.rcl_get_zero_initialized_context();
            Assert.That(context, Is.EqualTo(default(rcl_context_t)));
        }

        [Test]
        public void GetDefaultAllocator()
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            Assert.That(allocator.allocate, Is.Not.EqualTo(IntPtr.Zero));
            Assert.That(allocator.deallocate, Is.Not.EqualTo(IntPtr.Zero));
            Assert.That(allocator.reallocate, Is.Not.EqualTo(IntPtr.Zero));
            Assert.That(allocator.zero_allocate, Is.Not.EqualTo(IntPtr.Zero));
        }

        [Test]
        public void GetZeroInitializedInitOptions()
        {
            rcl_init_options_t init_options = NativeRcl.rcl_get_zero_initialized_init_options();
            Assert.That(init_options, Is.EqualTo(default(rcl_init_options_t)));
        }

        [Test]
        public void RequestIdHeaderIsBlittableWithoutManagedGuidArray()
        {
            FieldInfo writerGuid = typeof(rcl_rmw_request_id_t).GetField("writer_guid");

            Assert.That(writerGuid, Is.Null);
            // 16-byte writer_guid plus 8-byte int64 sequence number in rmw_request_id_t.
            Assert.That(Marshal.SizeOf<rcl_rmw_request_id_t>(), Is.EqualTo(24));
        }

        [Test]
        public void NativeLayoutSizesMatchRclHeaders()
        {
            Assert.That(
                Marshal.SizeOf<rcl_node_t>(),
                Is.EqualTo(checked((int)NativeRclInterface.rclcs_sizeof_rcl_node_t().ToUInt64())));
            Assert.That(
                Marshal.SizeOf<rcl_context_t>(),
                Is.EqualTo(checked((int)NativeRclInterface.rclcs_sizeof_rcl_context_t().ToUInt64())));
            Assert.That(
                Marshal.SizeOf<rcl_wait_set_t>(),
                Is.EqualTo(checked((int)NativeRclInterface.rclcs_sizeof_rcl_wait_set_t().ToUInt64())));
            Assert.That(
                Marshal.SizeOf<rcl_rmw_request_id_t>(),
                Is.EqualTo(checked((int)NativeRclInterface.rclcs_sizeof_rcl_rmw_request_id_t().ToUInt64())));
        }

        [Test]
        public void NativeLayoutOffsetsMatchAbiChecks()
        {
            if (IntPtr.Size != 8)
            {
                Assert.Ignore("64-bit ABI offset assertions apply only on 64-bit runtimes.");
            }
            Assert.That(Marshal.SizeOf<rcl_allocator_t>(), Is.EqualTo(40));
            Assert.That(Marshal.OffsetOf<rcl_allocator_t>("allocate").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_allocator_t>("deallocate").ToInt32(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_allocator_t>("reallocate").ToInt32(), Is.EqualTo(16));
            Assert.That(Marshal.OffsetOf<rcl_allocator_t>("zero_allocate").ToInt32(), Is.EqualTo(24));
            Assert.That(Marshal.OffsetOf<rcl_allocator_t>("state").ToInt32(), Is.EqualTo(32));

            Assert.That(Marshal.SizeOf<rcl_arguments_t>(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_arguments_t>("impl").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.SizeOf<rcl_init_options_t>(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_init_options_t>("impl").ToInt32(), Is.EqualTo(0));

            Assert.That(Marshal.SizeOf<rcl_context_t>(), Is.EqualTo(24));
            Assert.That(Marshal.OffsetOf<rcl_context_t>("global_arguments").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_context_t>("impl").ToInt32(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_context_t>("instance_id_storage").ToInt32(), Is.EqualTo(16));

            Assert.That(Marshal.SizeOf<rcl_node_t>(), Is.EqualTo(16));
            Assert.That(Marshal.OffsetOf<rcl_node_t>("context").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_node_t>("impl").ToInt32(), Is.EqualTo(8));

            Assert.That(Marshal.SizeOf<rcl_guard_condition_t>(), Is.EqualTo(16));
            Assert.That(Marshal.OffsetOf<rcl_guard_condition_t>("context").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_guard_condition_t>("impl").ToInt32(), Is.EqualTo(8));

            Assert.That(Marshal.SizeOf<rcl_publisher_t>(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_publisher_t>("impl").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.SizeOf<rcl_subscription_t>(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_subscription_t>("impl").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.SizeOf<rcl_client_t>(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_client_t>("impl").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.SizeOf<rcl_service_t>(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_service_t>("impl").ToInt32(), Is.EqualTo(0));

            Assert.That(Marshal.SizeOf<rcl_rmw_request_id_t>(), Is.EqualTo(24));
            Assert.That(Marshal.OffsetOf<rcl_rmw_request_id_t>("writer_guid_0").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_rmw_request_id_t>("writer_guid_1").ToInt32(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_rmw_request_id_t>("sequence_number").ToInt32(), Is.EqualTo(16));

            Assert.That(Marshal.SizeOf<rcl_wait_set_t>(), Is.EqualTo(104));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("subscriptions").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("size_of_subscriptions").ToInt32(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("guard_conditions").ToInt32(), Is.EqualTo(16));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("size_of_guard_conditions").ToInt32(), Is.EqualTo(24));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("timers").ToInt32(), Is.EqualTo(32));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("size_of_timers").ToInt32(), Is.EqualTo(40));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("clients").ToInt32(), Is.EqualTo(48));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("size_of_clients").ToInt32(), Is.EqualTo(56));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("services").ToInt32(), Is.EqualTo(64));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("size_of_services").ToInt32(), Is.EqualTo(72));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("events").ToInt32(), Is.EqualTo(80));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("size_of_events").ToInt32(), Is.EqualTo(88));
            Assert.That(Marshal.OffsetOf<rcl_wait_set_t>("impl").ToInt32(), Is.EqualTo(96));

            Assert.That(Marshal.SizeOf<rcl_clock_t>(), Is.EqualTo(80));
            Assert.That(Marshal.OffsetOf<rcl_clock_t>("type").ToInt32(), Is.EqualTo(0));
            Assert.That(Marshal.OffsetOf<rcl_clock_t>("jump_callbacks").ToInt32(), Is.EqualTo(8));
            Assert.That(Marshal.OffsetOf<rcl_clock_t>("num_jump_callbacks").ToInt32(), Is.EqualTo(16));
            Assert.That(Marshal.OffsetOf<rcl_clock_t>("get_now").ToInt32(), Is.EqualTo(24));
            Assert.That(Marshal.OffsetOf<rcl_clock_t>("data").ToInt32(), Is.EqualTo(32));
            Assert.That(Marshal.OffsetOf<rcl_clock_t>("allocator").ToInt32(), Is.EqualTo(40));
        }

        [Test]
        public void InitOptionsInit()
        {
            rcl_init_options_t init_options = NativeRcl.rcl_get_zero_initialized_init_options();
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            int ret = NativeRcl.rcl_init_options_init(ref init_options, allocator);
            Assert.That((RCLReturnEnum)ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
            ret = NativeRcl.rcl_init_options_fini(ref init_options);
            Assert.That((RCLReturnEnum)ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
        }

        [Test]
        public void GetErrorString()
        {
            NativeRcl.rcl_reset_error();
            string message = Utils.GetRclErrorString();
            Assert.That(message, Is.EqualTo("error not set"));
        }

        [Test]
        public void ResetError()
        {
            NativeRcl.rcl_reset_error();
            Assert.That(Utils.GetRclErrorString(), Is.EqualTo("error not set"));
        }

        [Test]
        public void InitValidArgs()
        {
            rcl_init_options_t init_options = NativeRcl.rcl_get_zero_initialized_init_options();
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            int initRet = NativeRcl.rcl_init_options_init(ref init_options, allocator);
            Assert.That((RCLReturnEnum)initRet, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
            rcl_context_t context = NativeRcl.rcl_get_zero_initialized_context();

            var ret = (RCLReturnEnum)NativeRcl.rcl_init(
                2, new string[] { "foo", "bar" }, ref init_options, ref context);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));

            Assert.That(NativeRcl.rcl_context_is_valid(ref context), Is.True);
            ret = (RCLReturnEnum)NativeRcl.rcl_shutdown(ref context);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
            ret = (RCLReturnEnum)NativeRcl.rcl_init_options_fini(ref init_options);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());

            ret = (RCLReturnEnum)NativeRcl.rcl_context_fini(ref context);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
        }
    }

    [TestFixture]
    public class NodeInitialize
    {
        rcl_context_t context = new rcl_context_t();

        [SetUp]
        public void SetUp()
        {
            RCLInitialize.InitRcl(ref context);
        }

        [TearDown]
        public void TearDown()
        {
            RCLInitialize.ShutdownRcl(ref context);
        }

        [Test]
        public void GetZeroInitializedNode()
        {
            rcl_node_t node = NativeRcl.rcl_get_zero_initialized_node();
            Assert.That(node, Is.EqualTo(default(rcl_node_t)));
        }

        [Test]
        public void NodeGetDefaultOptions()
        {
            IntPtr defaultNodeOptions = NativeRclInterface.rclcs_node_create_default_options();
            Assert.That(defaultNodeOptions, Is.Not.EqualTo(IntPtr.Zero));
            TestUtils.AssertRetOk(NativeRclInterface.rclcs_node_dispose_options(defaultNodeOptions));
        }

        [Test]
        public void NodeOptionsSetEnableRosout()
        {
            IntPtr defaultNodeOptions = NativeRclInterface.rclcs_node_create_default_options();
            Assert.That(defaultNodeOptions, Is.Not.EqualTo(IntPtr.Zero));
            try
            {
                TestUtils.AssertRetOk(NativeRclInterface.rclcs_node_options_set_enable_rosout(defaultNodeOptions, false));
            }
            finally
            {
                TestUtils.AssertRetOk(NativeRclInterface.rclcs_node_dispose_options(defaultNodeOptions));
            }
        }

        [Test]
        public void NodeDisposeOptionsAcceptsNull()
        {
            TestUtils.AssertRetOk(NativeRclInterface.rclcs_node_dispose_options(IntPtr.Zero));
        }

        public static void InitNode(ref rcl_node_t node, ref IntPtr nodeOptions, ref rcl_context_t context)
        {
            node = NativeRcl.rcl_get_zero_initialized_node();

            nodeOptions = NativeRclInterface.rclcs_node_create_default_options();
            Assert.That(nodeOptions, Is.Not.EqualTo(IntPtr.Zero));
            string name = "node_test";
            string nodeNamespace = "/ns";

            var ret = (RCLReturnEnum)NativeRcl.rcl_node_init(
                ref node, name, nodeNamespace, ref context, nodeOptions);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK));
        }

        public static void ShutdownNode(ref rcl_node_t node, IntPtr nodeOptions)
        {
            TestUtils.AssertRetOk(NativeRcl.rcl_node_fini(ref node));
            if (nodeOptions != IntPtr.Zero)
            {
                TestUtils.AssertRetOk(NativeRclInterface.rclcs_node_dispose_options(nodeOptions));
            }
        }

        [Test]
        public void NodeInitShutdown()
        {
            rcl_node_t node = new rcl_node_t();
            IntPtr nodeOptions = new IntPtr();

            InitNode(ref node, ref nodeOptions, ref context);
            ShutdownNode(ref node, nodeOptions);
        }
    }
}
