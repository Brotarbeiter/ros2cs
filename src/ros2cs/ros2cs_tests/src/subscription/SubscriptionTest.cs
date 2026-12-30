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
// - Split SubscriptionTest into partial files under src/subscription/.

using NUnit.Framework;
using System;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;

namespace ROS2.Test
{
    [TestFixture]
    public partial class SubscriptionTest
    {
        INode node;
        Publisher<std_msgs.msg.Int32> publisher;
        private const double SpinOnceTimeoutSeconds = 0.01;
        private static readonly TimeSpan EndpointDiscoveryTimeout = TimeSpan.FromSeconds(5);
        private const int DefaultQosDepth = 10;
        private const int DefaultQosDrainSpins = DefaultQosDepth + 1;
        private const int SensorDataQosDepth = 5;
        private const int IncompatibleQosPublishAttempts = 3;

        [OneTimeSetUp]
        public void OneTimeSetUp()
        {
            Ros2cs.Init();
        }

        [OneTimeTearDown]
        public void OneTimeTearDown()
        {
            if (Ros2cs.Ok())
            {
                Ros2cs.Shutdown();
            }
        }

        [SetUp]
        public void SetUp()
        {
            node = Ros2cs.CreateNode("subscription_test_node");
            publisher = node.CreatePublisher<std_msgs.msg.Int32>("subscription_test_topic");
        }

        [TearDown]
        public void TearDown()
        {
            publisher.Dispose();
            node.Dispose();
        }

        private void AssertPublisherMatch(Publisher<std_msgs.msg.Int32> candidate)
        {
            Assert.That(
                SpinWait.SpinUntil(
                    () => candidate.GetSubscriptionCountForTests() > 0,
                    EndpointDiscoveryTimeout),
                Is.True,
                "DDS publisher did not match a subscriber in time");
        }

        [Test]
        public void SubscriptionTriggerCallback()
        {
            bool callbackTriggered = false;
            node.CreateSubscription<std_msgs.msg.Int32>("subscription_test_topic", (msg) => { callbackTriggered = true; });
            using var publishedMsg = new std_msgs.msg.Int32();
            publisher.Publish(publishedMsg);
            Ros2cs.SpinOnce(node, SpinOnceTimeoutSeconds);

            Assert.That(callbackTriggered, Is.True);
        }

        [Test]
        public void WaitSetDispatchesReadySubscriptionWithoutDispatchingIdleSubscription()
        {
            Assume.That(Ros2cs.ActiveSpinModeForTests, Is.EqualTo("wait-set"));
            using var readyPublisher =
                node.CreatePublisher<std_msgs.msg.Int32>("ready_only_subscription_topic");
            using var idlePublisher =
                node.CreatePublisher<std_msgs.msg.Int32>("idle_only_subscription_topic");
            int readyCallbackCount = 0;
            int idleCallbackCount = 0;
            Subscription<std_msgs.msg.Int32> readySubscription = node.CreateSubscription<std_msgs.msg.Int32>(
                "ready_only_subscription_topic",
                _ => Interlocked.Increment(ref readyCallbackCount));
            Subscription<std_msgs.msg.Int32> idleSubscription = node.CreateSubscription<std_msgs.msg.Int32>(
                "idle_only_subscription_topic",
                _ => Interlocked.Increment(ref idleCallbackCount));

            Assert.That(SpinWait.SpinUntil(
                () => readyPublisher.GetSubscriptionCountForTests() > 0 &&
                      idlePublisher.GetSubscriptionCountForTests() > 0,
                EndpointDiscoveryTimeout), Is.True, "DDS publishers did not match ready-only subscriptions");

            using var message = new std_msgs.msg.Int32();
            readyPublisher.Publish(message);

            Assert.That(SpinWait.SpinUntil(() =>
            {
                Ros2cs.SpinOnce(node, SpinOnceTimeoutSeconds);
                return readyCallbackCount == 1;
            }, EndpointDiscoveryTimeout), Is.True, "Ready subscription was not dispatched");
            Assert.That(idleCallbackCount, Is.Zero);
            Assert.That(GetPrivateField(idleSubscription, "takeMessage"), Is.Null);
            Assert.That(GetPrivateField(readySubscription, "takeMessage"), Is.Null);
        }

        [Test]
        public void WaitSetCompactsDisposedSubscriptionBeforeRegistration()
        {
            Assume.That(Ros2cs.ActiveSpinModeForTests, Is.EqualTo("wait-set"));
            using var firstPublisher =
                node.CreatePublisher<std_msgs.msg.Int32>("disposed_snapshot_first_topic");
            using var disposedPublisher =
                node.CreatePublisher<std_msgs.msg.Int32>("disposed_snapshot_disposed_topic");
            using var lastPublisher =
                node.CreatePublisher<std_msgs.msg.Int32>("disposed_snapshot_last_topic");
            int firstCallbackCount = 0;
            int lastCallbackCount = 0;
            node.CreateSubscription<std_msgs.msg.Int32>(
                "disposed_snapshot_first_topic",
                _ => Interlocked.Increment(ref firstCallbackCount));
            Subscription<std_msgs.msg.Int32> disposedSubscription = node.CreateSubscription<std_msgs.msg.Int32>(
                "disposed_snapshot_disposed_topic",
                _ => { });
            node.CreateSubscription<std_msgs.msg.Int32>(
                "disposed_snapshot_last_topic",
                _ => Interlocked.Increment(ref lastCallbackCount));

            Assert.That(SpinWait.SpinUntil(
                () => firstPublisher.GetSubscriptionCountForTests() > 0 &&
                      lastPublisher.GetSubscriptionCountForTests() > 0,
                EndpointDiscoveryTimeout), Is.True, "DDS publishers did not match surviving subscriptions");

            using var lastMessage = new std_msgs.msg.Int32();
            lastPublisher.Publish(lastMessage);

            using var snapshotReady = new ManualResetEventSlim();
            using var allowRegistration = new ManualResetEventSlim();
            Ros2cs.SpinSnapshotReadyHookForTests = () =>
            {
                snapshotReady.Set();
                if (!allowRegistration.Wait(EndpointDiscoveryTimeout))
                {
                    throw new TimeoutException("Spin registration was not released");
                }
            };

            Task spinTask = null;
            bool spinCompleted = false;
            Exception spinException = null;
            try
            {
                spinTask = Task.Run(() => Ros2cs.SpinOnce(node, 0.1));
                Assert.That(snapshotReady.Wait(EndpointDiscoveryTimeout), Is.True, "Spin snapshot was not captured");
                disposedSubscription.Dispose();
                allowRegistration.Set();
            }
            finally
            {
                Ros2cs.SpinSnapshotReadyHookForTests = null;
                allowRegistration.Set();
                spinCompleted = spinTask == null || SpinWait.SpinUntil(
                    () => spinTask.IsCompleted,
                    EndpointDiscoveryTimeout);
                spinException = spinTask?.Exception;
            }

            Assert.That(spinCompleted, Is.True, "Spin did not finish after disposed registration");
            Assert.That(spinException, Is.Null, spinException?.ToString());
            Assert.That(firstCallbackCount, Is.Zero);
            Assert.That(lastCallbackCount, Is.EqualTo(1));
        }

        [Test]
        public void RepeatedSpinOnceReusesSnapshotStorage()
        {
            node.CreateSubscription<std_msgs.msg.Int32>(
                "snapshot_reuse_allocation_topic",
                _ => { });

            for (int i = 0; i < 8; i++)
            {
                Ros2cs.SpinOnce(node, 0.0);
            }

            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            const int measuredSpins = 32;
            long allocatedStart = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < measuredSpins; i++)
            {
                Ros2cs.SpinOnce(node, 0.0);
            }

            double allocatedPerSpin =
                (double)(GC.GetAllocatedBytesForCurrentThread() - allocatedStart) / measuredSpins;
            Assert.That(allocatedPerSpin, Is.LessThan(128.0));
        }

        [Test]
        public void NestedSpinOnAnotherNodePreservesOuterSnapshot()
        {
            using var outerNode = Ros2cs.CreateNode("nested_snapshot_outer_node");
            using var innerNode = Ros2cs.CreateNode("nested_snapshot_inner_node");
            using var firstOuterPublisher =
                outerNode.CreatePublisher<std_msgs.msg.Int32>("nested_snapshot_outer_topic");
            using var secondOuterPublisher =
                outerNode.CreatePublisher<std_msgs.msg.Int32>("nested_snapshot_outer_topic_two");
            using var firstInnerPublisher =
                innerNode.CreatePublisher<std_msgs.msg.Int32>("nested_snapshot_inner_topic");
            using var secondInnerPublisher =
                innerNode.CreatePublisher<std_msgs.msg.Int32>("nested_snapshot_inner_topic_two");
            using var firstOuterMessage = new std_msgs.msg.Int32();
            using var secondOuterMessage = new std_msgs.msg.Int32();
            using var firstInnerMessage = new std_msgs.msg.Int32();
            using var secondInnerMessage = new std_msgs.msg.Int32();
            int outerCallbackCount = 0;
            int innerCallbackCount = 0;
            int firstOuterCallbackCount = 0;
            int secondOuterCallbackCount = 0;
            bool outerSnapshotPreserved = false;
            void OnFirstOuterMessage(std_msgs.msg.Int32 message)
            {
                Interlocked.Increment(ref firstOuterCallbackCount);
                ++outerCallbackCount;

                var snapshot = GetSubscriptionSnapshot();
                var first = snapshot[0];
                var second = snapshot[1];
                SpinWait.SpinUntil(() =>
                {
                    Ros2cs.SpinOnce(innerNode, SpinOnceTimeoutSeconds);
                    return innerCallbackCount == 2;
                }, EndpointDiscoveryTimeout);
                outerSnapshotPreserved = first != null &&
                    ReferenceEquals(first, snapshot[0]) && ReferenceEquals(second, snapshot[1]);
            }

            void OnSecondOuterMessage(std_msgs.msg.Int32 message)
            {
                Interlocked.Increment(ref secondOuterCallbackCount);
                Interlocked.Increment(ref outerCallbackCount);
            }

            outerNode.CreateSubscription<std_msgs.msg.Int32>("nested_snapshot_outer_topic", OnFirstOuterMessage);
            outerNode.CreateSubscription<std_msgs.msg.Int32>("nested_snapshot_outer_topic_two", OnSecondOuterMessage);
            innerNode.CreateSubscription<std_msgs.msg.Int32>(
                "nested_snapshot_inner_topic",
                _ => Interlocked.Increment(ref innerCallbackCount));
            innerNode.CreateSubscription<std_msgs.msg.Int32>(
                "nested_snapshot_inner_topic_two",
                _ => Interlocked.Increment(ref innerCallbackCount));

            Assert.That(
                SpinWait.SpinUntil(
                    () => firstOuterPublisher.GetSubscriptionCountForTests() > 0 &&
                          secondOuterPublisher.GetSubscriptionCountForTests() > 0 &&
                          firstInnerPublisher.GetSubscriptionCountForTests() > 0 &&
                          secondInnerPublisher.GetSubscriptionCountForTests() > 0,
                    EndpointDiscoveryTimeout),
                Is.True,
                "DDS publishers did not match nested snapshot subscriptions");

            Ros2cs.SpinOnce(outerNode, 0.0);

            firstOuterPublisher.Publish(firstOuterMessage);
            secondOuterPublisher.Publish(secondOuterMessage);
            firstInnerPublisher.Publish(firstInnerMessage);
            secondInnerPublisher.Publish(secondInnerMessage);

            for (int i = 0; i < 10 && outerCallbackCount < 2; i++)
            {
                Ros2cs.SpinOnce(outerNode, SpinOnceTimeoutSeconds);
            }

            Assert.That(outerCallbackCount, Is.EqualTo(2));
            Assert.That(firstOuterCallbackCount, Is.EqualTo(1));
            Assert.That(secondOuterCallbackCount, Is.EqualTo(1));
            Assert.That(innerCallbackCount, Is.EqualTo(2));
            Assert.That(outerSnapshotPreserved, Is.True, "Nested spin changed the active outer snapshot");
        }

        [Test]
        public void ConcurrentSpinOnSeparateNodesUsesIndependentSnapshots()
        {
            using var firstNode = Ros2cs.CreateNode("concurrent_snapshot_first_node");
            using var secondNode = Ros2cs.CreateNode("concurrent_snapshot_second_node");
            using var firstPublisher =
                firstNode.CreatePublisher<std_msgs.msg.Int32>("concurrent_snapshot_first_topic");
            using var secondPublisher =
                secondNode.CreatePublisher<std_msgs.msg.Int32>("concurrent_snapshot_second_topic");

            using var firstCallbackStarted = new ManualResetEventSlim(false);
            using var releaseFirstCallback = new ManualResetEventSlim(false);
            bool firstCallbackReleased = false;
            bool secondCallbackRan = false;
            bool firstSpinCompleted = false;
            Exception firstSpinException = null;
            firstNode.CreateSubscription<std_msgs.msg.Int32>("concurrent_snapshot_first_topic", _ =>
            {
                firstCallbackStarted.Set();
                firstCallbackReleased = releaseFirstCallback.Wait(EndpointDiscoveryTimeout);
            });
            secondNode.CreateSubscription<std_msgs.msg.Int32>(
                "concurrent_snapshot_second_topic", _ => secondCallbackRan = true);

            Assert.That(SpinWait.SpinUntil(
                () => firstPublisher.GetSubscriptionCountForTests() > 0 &&
                      secondPublisher.GetSubscriptionCountForTests() > 0,
                EndpointDiscoveryTimeout), Is.True, "DDS publishers did not match concurrent snapshot subscriptions");

            using var firstMessage = new std_msgs.msg.Int32();
            using var secondMessage = new std_msgs.msg.Int32();
            ISubscriptionBase[] firstSnapshot = null;
            Task firstSpin = Task.Run(() =>
            {
                Ros2cs.SpinOnce(firstNode, 0.0);
                firstSnapshot = GetSubscriptionSnapshot();
                firstPublisher.Publish(firstMessage);
                SpinWait.SpinUntil(() =>
                {
                    Ros2cs.SpinOnce(firstNode, SpinOnceTimeoutSeconds);
                    return firstCallbackStarted.IsSet;
                }, EndpointDiscoveryTimeout);
            });
            try
            {
                Assert.That(firstCallbackStarted.Wait(EndpointDiscoveryTimeout), Is.True);
                Ros2cs.SpinOnce(secondNode, 0.0);
                var secondSnapshot = GetSubscriptionSnapshot();
                Assert.That(firstSnapshot, Is.Not.Null);
                Assert.That(secondSnapshot, Is.Not.Null);
                Assert.That(secondSnapshot, Is.Not.SameAs(firstSnapshot), "Spin threads shared a subscription snapshot");

                secondPublisher.Publish(secondMessage);
                Assert.That(SpinWait.SpinUntil(() =>
                {
                    Ros2cs.SpinOnce(secondNode, SpinOnceTimeoutSeconds);
                    return secondCallbackRan;
                }, EndpointDiscoveryTimeout), Is.True);
            }
            finally
            {
                releaseFirstCallback.Set();
                firstSpinCompleted = SpinWait.SpinUntil(
                    () => firstSpin.IsCompleted,
                    EndpointDiscoveryTimeout);
                firstSpinException = firstSpin.Exception;
            }
            Assert.That(firstSpinCompleted, Is.True, "First spin did not finish");
            Assert.That(firstSpin.IsFaulted, Is.False, firstSpinException?.ToString());
            Assert.That(firstCallbackReleased, Is.True, "First callback timed out during the second spin");
        }

        private static ISubscriptionBase[] GetSubscriptionSnapshot()
        {
            var field = typeof(Ros2cs).GetField("spinSubscriptionSnapshot", BindingFlags.NonPublic | BindingFlags.Static);
            return (ISubscriptionBase[])field.GetValue(null);
        }

        private static object GetPrivateField(object instance, string fieldName)
        {
            var field = instance.GetType().GetField(fieldName, BindingFlags.NonPublic | BindingFlags.Instance);
            return field.GetValue(instance);
        }
    }
}
