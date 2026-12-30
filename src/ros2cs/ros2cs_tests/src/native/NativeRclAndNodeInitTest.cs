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
