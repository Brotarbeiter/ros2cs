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
// - Added missing native subscription cleanup in the subscription fixture.
// - Fixed native publisher allocation parameter and wait-set cleanup in native tests.
// - Asserted native option-dispose return codes for wrappers that expose rcl fini.
// - Split publisher, subscription and wait-set native fixtures from NativeMethodsTest.cs into src/native/.

using NUnit.Framework;
using System;
using ROS2.Test;
using ROS2.Internal;

namespace ROS2.TestNativeMethods
{
    [TestFixture]
    public class PublisherInitialize
    {
        rcl_context_t context;
        rcl_node_t node;
        IntPtr nodeOptions = new IntPtr();

        [OneTimeSetUp]
        public void OneTimeSetUp()
        {
            RCLInitialize.InitRcl(ref context);
            NodeInitialize.InitNode(ref node, ref nodeOptions, ref context);
        }

        [OneTimeTearDown]
        public void OneTimeTearDown()
        {
            NodeInitialize.ShutdownNode(ref node, nodeOptions);
            RCLInitialize.ShutdownRcl(ref context);
        }

        [Test]
        public void PublisherCreateOptions()
        {
            using (QualityOfServiceProfile qos = new QualityOfServiceProfile())
            {
                IntPtr publisherOptions = NativeRclInterface.rclcs_publisher_create_options(qos.handle);
                Assert.That(publisherOptions, Is.Not.EqualTo(IntPtr.Zero));
                NativeRclInterface.rclcs_publisher_dispose_options(publisherOptions);
            }
        }

        [Test]
        public void GetZeroInitializedPublisher()
        {
            rcl_publisher_t publisher = NativeRcl.rcl_get_zero_initialized_publisher();
            Assert.That(publisher, Is.EqualTo(default(rcl_publisher_t)));
        }

        public static void InitPublisher(
            ref rcl_publisher_t publisher, ref rcl_node_t node, ref IntPtr publisherOptions)
        {
            publisher = NativeRcl.rcl_get_zero_initialized_publisher();
            using (QualityOfServiceProfile qos = new QualityOfServiceProfile())
            {
                publisherOptions = NativeRclInterface.rclcs_publisher_create_options(qos.handle);
            }
            Assert.That(publisherOptions, Is.Not.EqualTo(IntPtr.Zero));
            using var msg = new std_msgs.msg.Bool();
            MessageInternals msgInternals = msg;
            IntPtr typeSupportHandle = msgInternals.TypeSupportHandle;
            var ret = (RCLReturnEnum)NativeRcl.rcl_publisher_init(
                ref publisher, ref node, typeSupportHandle, "publisher_test_topic", publisherOptions);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
        }

        public static void ShutdownPublisher(
            ref rcl_publisher_t publisher, ref rcl_node_t node, IntPtr publisherOptions)
        {
            var ret = (RCLReturnEnum)NativeRcl.rcl_publisher_fini(ref publisher, ref node);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
            if (publisherOptions != IntPtr.Zero)
            {
                NativeRclInterface.rclcs_publisher_dispose_options(publisherOptions);
            }
        }

        [Test]
        public void PublisherInit()
        {
            rcl_publisher_t publisher = new rcl_publisher_t();
            IntPtr publisherOptions = new IntPtr();
            InitPublisher(ref publisher, ref node, ref publisherOptions);
            ShutdownPublisher(ref publisher, ref node, publisherOptions);
        }
    }

    [TestFixture]
    public class Publisher
    {
        rcl_context_t context;
        rcl_node_t node;
        IntPtr nodeOptions = new IntPtr();

        [OneTimeSetUp]
        public void OneTimeSetUp()
        {
            RCLInitialize.InitRcl(ref context);
            NodeInitialize.InitNode(ref node, ref nodeOptions, ref context);
        }

        [OneTimeTearDown]
        public void OneTimeTearDown()
        {
            NodeInitialize.ShutdownNode(ref node, nodeOptions);
            RCLInitialize.ShutdownRcl(ref context);
        }

        [Test]
        public void PublisherPublish()
        {
            rcl_publisher_t publisher = new rcl_publisher_t();
            IntPtr publisherOptions = new IntPtr();
            PublisherInitialize.InitPublisher(ref publisher, ref node, ref publisherOptions);
            using var msg = new std_msgs.msg.Bool();

            var ret = (RCLReturnEnum)NativeRcl.rcl_publish(ref publisher, msg.Handle, IntPtr.Zero);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
            PublisherInitialize.ShutdownPublisher(ref publisher, ref node, publisherOptions);
        }
    }

    [TestFixture]
    public class SubscriptionInitialize
    {
        [Test]
        public void GetZeroInitializedSubscription()
        {
            rcl_subscription_t subscription = NativeRcl.rcl_get_zero_initialized_subscription();
            Assert.That(subscription, Is.EqualTo(default(rcl_subscription_t)));
        }

        [Test]
        public void SubscriptionCreateOptions()
        {
            using (QualityOfServiceProfile qos = new QualityOfServiceProfile())
            {
                IntPtr subscriptionOptions = NativeRclInterface.rclcs_subscription_create_options(qos.handle);
                Assert.That(subscriptionOptions, Is.Not.EqualTo(IntPtr.Zero));
                TestUtils.AssertRetOk(NativeRclInterface.rclcs_subscription_dispose_options(subscriptionOptions));
            }
        }

        [Test]
        public void SubscriptionDisposeOptionsAcceptsNull()
        {
            TestUtils.AssertRetOk(NativeRclInterface.rclcs_subscription_dispose_options(IntPtr.Zero));
        }

        public static void InitSubscription(
            ref rcl_subscription_t subscription, ref IntPtr subscriptionOptions, ref rcl_node_t node)
        {
            subscription = NativeRcl.rcl_get_zero_initialized_subscription();
            using (QualityOfServiceProfile qos = new QualityOfServiceProfile())
            {
                subscriptionOptions = NativeRclInterface.rclcs_subscription_create_options(qos.handle);
            }
            Assert.That(subscriptionOptions, Is.Not.EqualTo(IntPtr.Zero));
            using var msg = new std_msgs.msg.Bool();
            MessageInternals msgInternals = msg;
            IntPtr typeSupportHandle = msgInternals.TypeSupportHandle;
            var ret = (RCLReturnEnum)NativeRcl.rcl_subscription_init(
                ref subscription, ref node, typeSupportHandle, "/subscriber_test_topic", subscriptionOptions);
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
        }

        public static void ShutdownSubscription(
            ref rcl_subscription_t subscription, IntPtr subscriptionOptions, ref rcl_node_t node)
        {
            var ret = (RCLReturnEnum)NativeRcl.rcl_subscription_fini(ref subscription, ref node);
            if (subscriptionOptions != IntPtr.Zero)
            {
                TestUtils.AssertRetOk(NativeRclInterface.rclcs_subscription_dispose_options(subscriptionOptions));
            }
            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
        }

        [Test]
        public void SubscriptionInit()
        {
            rcl_context_t context = new rcl_context_t();
            rcl_node_t node = new rcl_node_t();
            IntPtr nodeOptions = new IntPtr();

            RCLInitialize.InitRcl(ref context);
            NodeInitialize.InitNode(ref node, ref nodeOptions, ref context);

            rcl_subscription_t subscription = new rcl_subscription_t();
            IntPtr subscriptionOptions = new IntPtr();

            InitSubscription(ref subscription, ref subscriptionOptions, ref node);
            ShutdownSubscription(ref subscription, subscriptionOptions, ref node);

            NodeInitialize.ShutdownNode(ref node, nodeOptions);
            RCLInitialize.ShutdownRcl(ref context);
        }
    }

    [TestFixture]
    public class Subscription
    {
        rcl_context_t context;
        rcl_node_t node;
        IntPtr nodeOptions = new IntPtr();
        rcl_subscription_t subscription;
        IntPtr subscriptionOptions = new IntPtr();

        [SetUp]
        public void SetUp()
        {
            RCLInitialize.InitRcl(ref context);
            NodeInitialize.InitNode(ref node, ref nodeOptions, ref context);
            SubscriptionInitialize.InitSubscription(ref subscription, ref subscriptionOptions, ref node);
        }

        [TearDown]
        public void TearDown()
        {
            SubscriptionInitialize.ShutdownSubscription(ref subscription, subscriptionOptions, ref node);
            NodeInitialize.ShutdownNode(ref node, nodeOptions);
            RCLInitialize.ShutdownRcl(ref context);
        }

        [Test]
        public void SubscriptionIsValid()
        {
            Assert.That(NativeRcl.rcl_subscription_is_valid(ref subscription), Is.True);
        }

        [Test]
        public void SubscriptionTakeEmptyReturnsTakeFailed()
        {
            using var msg = new std_msgs.msg.Bool();
            MessageInternals msgInternals = msg;

            var ret = (RCLReturnEnum)NativeRcl.rcl_take(
                ref subscription,
                msgInternals.Handle,
                IntPtr.Zero,
                IntPtr.Zero);

            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_SUBSCRIPTION_TAKE_FAILED));
        }

        [Test]
        public void WaitSetAddSubscription()
        {
            NativeRcl.rcl_reset_error();

            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            rcl_wait_set_t waitSet = NativeRcl.rcl_get_zero_initialized_wait_set();
            bool waitSetInitialized = false;
            try
            {
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_init(
                    ref waitSet,
                    (UIntPtr)1,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    ref context,
                    allocator
                ));
                waitSetInitialized = true;
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_clear(ref waitSet));

                Assert.That(NativeRcl.rcl_subscription_is_valid(ref subscription), Is.True);
                UIntPtr index = (UIntPtr)42;
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_add_subscription(ref waitSet, ref subscription, ref index));
                Assert.That(index.ToUInt64(), Is.EqualTo(0));

                long timeout_ns = 10 * 1000 * 1000; // 10 ms expressed in rcl_wait nanoseconds.
                var ret = (RCLReturnEnum)NativeRcl.rcl_wait(ref waitSet, timeout_ns);
                Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_TIMEOUT));
            }
            finally
            {
                if (waitSetInitialized)
                {
                    TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_fini(ref waitSet));
                }
            }
        }
    }

    [TestFixture]
    public class WaitSet
    {
        rcl_context_t context;
        rcl_node_t node;
        IntPtr nodeOptions = new IntPtr();

        [OneTimeSetUp]
        public void OneTimeSetUp()
        {
            RCLInitialize.InitRcl(ref context);
            NodeInitialize.InitNode(ref node, ref nodeOptions, ref context);
        }

        [OneTimeTearDown]
        public void OneTimeTearDown()
        {
            NodeInitialize.ShutdownNode(ref node, nodeOptions);
            RCLInitialize.ShutdownRcl(ref context);
        }

        [Test]
        public void GetZeroInitializedWaitSet()
        {
            // NOTE: The struct rcl_wait_set_t contains size_t
            // fields that are set to UIntPtr in C# declaration,
            // not guaranteed to work for all C implemenations/platforms.
            rcl_wait_set_t waitSet = NativeRcl.rcl_get_zero_initialized_wait_set();
            Assert.That(waitSet, Is.EqualTo(default(rcl_wait_set_t)));
        }

        [Test]
        public void WaitSetInit()
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            rcl_wait_set_t waitSet = NativeRcl.rcl_get_zero_initialized_wait_set();
            TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_init(
                ref waitSet,
                (UIntPtr)1,
                (UIntPtr)0,
                (UIntPtr)0,
                (UIntPtr)0,
                (UIntPtr)0,
                (UIntPtr)0,
                ref context,
                allocator
            ));
            TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_fini(ref waitSet));
        }

        [Test]
        public void WaitSetClear()
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            rcl_wait_set_t waitSet = NativeRcl.rcl_get_zero_initialized_wait_set();
            bool waitSetInitialized = false;
            try
            {
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_init(
                    ref waitSet,
                    (UIntPtr)1,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    ref context,
                    allocator
                ));
                waitSetInitialized = true;
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_clear(ref waitSet));
            }
            finally
            {
                if (waitSetInitialized)
                {
                    TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_fini(ref waitSet));
                }
            }
        }

        [Test]
        public void WaitSetResize()
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            rcl_wait_set_t waitSet = NativeRcl.rcl_get_zero_initialized_wait_set();
            bool waitSetInitialized = false;
            try
            {
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_init(
                    ref waitSet,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    ref context,
                    allocator
                ));
                waitSetInitialized = true;

                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_resize(
                    ref waitSet,
                    (UIntPtr)1,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)1,
                    (UIntPtr)1,
                    (UIntPtr)0));
                Assert.That(waitSet.size_of_subscriptions.ToUInt64(), Is.EqualTo(1));
                Assert.That(waitSet.size_of_clients.ToUInt64(), Is.EqualTo(1));
                Assert.That(waitSet.size_of_services.ToUInt64(), Is.EqualTo(1));
            }
            finally
            {
                if (waitSetInitialized)
                {
                    TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_fini(ref waitSet));
                }
            }
        }
    }
}
