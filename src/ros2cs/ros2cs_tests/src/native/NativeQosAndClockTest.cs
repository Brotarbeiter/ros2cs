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
// - Added fail-fast native return checks and guarded cleanup in QoS native tests.
// - Split QoS and clock native fixtures from NativeMethodsTest.cs into src/native/.

using NUnit.Framework;
using System;
using ROS2.Test;
using ROS2.Internal;

namespace ROS2.TestNativeMethods
{
    [TestFixture]
    public class QualityOfService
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
        public void SetSubscriptionQosProfile()
        {
            rcl_subscription_t subscription = NativeRcl.rcl_get_zero_initialized_subscription();

            using (QualityOfServiceProfile qos = new QualityOfServiceProfile())
            {
                IntPtr subscriptionOptions = NativeRclInterface.rclcs_subscription_create_options(qos.handle);
                Assert.That(subscriptionOptions, Is.Not.EqualTo(IntPtr.Zero));
                bool subscriptionInitialized = false;
                try
                {
                    using var msg = new std_msgs.msg.Bool();
                    MessageInternals msgInternals = msg;
                    IntPtr typeSupportHandle = msgInternals.TypeSupportHandle;
                    TestUtils.AssertRetOk(NativeRcl.rcl_subscription_init(
                        ref subscription, ref node, typeSupportHandle, "/subscriber_test_topic", subscriptionOptions));
                    subscriptionInitialized = true;

                    Assert.That(NativeRcl.rcl_subscription_is_valid(ref subscription), Is.True);
                }
                finally
                {
                    if (subscriptionInitialized)
                    {
                        TestUtils.AssertRetOk(NativeRcl.rcl_subscription_fini(ref subscription, ref node));
                    }
                    TestUtils.AssertRetOk(NativeRclInterface.rclcs_subscription_dispose_options(subscriptionOptions));
                }
            }
        }
    }

    [TestFixture]
    public class QualityOfServiceProfileMethods
    {
        [Test]
        public void QosPolicyEnumsMatchRmwOrdinals()
        {
            Assert.That((int)HistoryPolicy.QOS_POLICY_HISTORY_SYSTEM_DEFAULT, Is.EqualTo(0));
            Assert.That((int)HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, Is.EqualTo(1));
            Assert.That((int)HistoryPolicy.QOS_POLICY_HISTORY_KEEP_ALL, Is.EqualTo(2));
            Assert.That((int)ReliabilityPolicy.QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT, Is.EqualTo(0));
            Assert.That((int)ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE, Is.EqualTo(1));
            Assert.That((int)ReliabilityPolicy.QOS_POLICY_RELIABILITY_BEST_EFFORT, Is.EqualTo(2));
            Assert.That((int)DurabilityPolicy.QOS_POLICY_DURABILITY_SYSTEM_DEFAULT, Is.EqualTo(0));
            Assert.That((int)DurabilityPolicy.QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, Is.EqualTo(1));
            Assert.That((int)DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE, Is.EqualTo(2));
            Assert.That((int)LivelinessPolicy.QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT, Is.EqualTo(0));
            Assert.That((int)LivelinessPolicy.QOS_POLICY_LIVELINESS_AUTOMATIC, Is.EqualTo(1));
            // Ordinal 2 was MANUAL_BY_NODE in older ROS 2/RMW headers; MANUAL_BY_TOPIC remains 3.
            Assert.That((int)LivelinessPolicy.QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC, Is.EqualTo(3));
        }

        [Test]
        public void InvalidQosPresetThrows()
        {
            Assert.Throws<RuntimeError>(
                () =>
                {
                    using var qos = new QualityOfServiceProfile((QosPresetProfile)999);
                });
        }

        [Test]
        public void QosPresetProfilesCreateNativeHandles()
        {
            foreach (QosPresetProfile preset in Enum.GetValues(typeof(QosPresetProfile)))
            {
                using var qos = new QualityOfServiceProfile(preset);
                Assert.That(qos.handle, Is.Not.EqualTo(IntPtr.Zero), preset.ToString());
            }
        }

        [Test]
        public void HistoryRejectsNegativeDepthAndKeepLastRejectsZero()
        {
            using var qos = new QualityOfServiceProfile();

            Assert.Throws<ArgumentOutOfRangeException>(
                () => qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 0));
            Assert.Throws<ArgumentOutOfRangeException>(
                () => qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, -1));
            Assert.Throws<ArgumentOutOfRangeException>(
                () => qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_ALL, -1));
            Assert.Throws<ArgumentOutOfRangeException>(
                () => qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_SYSTEM_DEFAULT, -1));
            Assert.DoesNotThrow(
                () => qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_ALL, 0));
        }

        [Test]
        public void SetLivelinessPolicyDoesNotThrow()
        {
            using var qos = new QualityOfServiceProfile();

            Assert.DoesNotThrow(
                () => qos.SetLiveliness(LivelinessPolicy.QOS_POLICY_LIVELINESS_AUTOMATIC));
        }

        [Test]
        public void SetDurationPoliciesDoNotThrow()
        {
            using var qos = new QualityOfServiceProfile();

            Assert.DoesNotThrow(() => qos.SetDeadline(TimeSpan.FromMilliseconds(20)));
            Assert.DoesNotThrow(() => qos.SetLifespan(TimeSpan.FromSeconds(1)));
            Assert.DoesNotThrow(() => qos.SetLivelinessLeaseDuration(TimeSpan.FromMilliseconds(200)));
        }

        [Test]
        public void SetDurationPoliciesRejectNegativeValues()
        {
            using var qos = new QualityOfServiceProfile();

            Assert.Throws<ArgumentOutOfRangeException>(() => qos.SetDeadline(TimeSpan.FromTicks(-1)));
            Assert.Throws<ArgumentOutOfRangeException>(() => qos.SetLifespan(TimeSpan.FromTicks(-1)));
            Assert.Throws<ArgumentOutOfRangeException>(
                () => qos.SetLivelinessLeaseDuration(TimeSpan.FromTicks(-1)));
        }

        [Test]
        public void SetPoliciesDoesNotThrow()
        {
            using var qos = new QualityOfServiceProfile();

            Assert.DoesNotThrow(
                () => qos.SetPolicies(
                    HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST,
                    10,
                    ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE,
                    DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE));
        }
    }

    [TestFixture]
    public class Clock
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
        public void CreateClock()
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            IntPtr clockHandle = NativeRclInterface.rclcs_ros_clock_create(ref allocator);
            Assert.That(clockHandle, Is.Not.EqualTo(IntPtr.Zero));
            NativeRclInterface.rclcs_ros_clock_dispose(clockHandle);
        }

        [Test]
        public void ClockGetNow()
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            IntPtr clockHandle = NativeRclInterface.rclcs_ros_clock_create(ref allocator);
            long queryNow = 0;
            NativeRcl.rcl_clock_get_now(clockHandle, ref queryNow);

            Assert.That(queryNow, Is.Not.EqualTo(0));

            NativeRclInterface.rclcs_ros_clock_dispose(clockHandle);
        }
    }
}
