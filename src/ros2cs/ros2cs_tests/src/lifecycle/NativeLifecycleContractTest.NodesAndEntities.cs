// Copyright 2026 Jianbin Liu.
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

using System;
using System.Runtime.CompilerServices;
using System.Threading;
using NUnit.Framework;
using example_interfaces.srv;

namespace ROS2.Test
{
    public partial class NativeLifecycleContractTest
    {
        [Test]
        public void NodeTryDisposeReportsSucceededThenAlreadyReleased()
        {
            Node node = (Node)Ros2cs.CreateNode("contract_node_success");

            Assert.That(node.TryDispose(out Exception first), Is.EqualTo(NativeReleaseResult.Succeeded));
            Assert.That(first, Is.Null);
            Assert.That(node.IsDisposed, Is.True);

            Assert.That(node.TryDispose(out Exception second), Is.EqualTo(NativeReleaseResult.AlreadyReleased));
            Assert.That(second, Is.Null);
            Assert.DoesNotThrow(() => node.Dispose());
        }

        [Test]
        public void NodeCleanupErrorIsTerminalStickyAndNeverRepeated()
        {
            Node node = (Node)Ros2cs.CreateNode("contract_node_terminal");
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.NodeFini, NativeLifecycleFault.FailAfterNativeCall, node));

            Assert.That(node.TryDispose(out Exception first), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            AssertHasRclError(first);
            Assert.That(node.IsDisposed, Is.True, "a terminal failure leaves no native ownership");

            Assert.That(node.TryDispose(out Exception second), Is.EqualTo(NativeReleaseResult.TerminalFailure),
                "a later call must not report AlreadyReleased after a failed release");
            Assert.That(second, Is.SameAs(first));
            Assert.DoesNotThrow(() => node.Dispose(), "only the call that ran cleanup throws");
            Assert.That(plan.NativeCalls, Is.EqualTo(1), "rcl_node_fini must never run twice");
        }

        [Test]
        public void NodeDisposeThrowsOnlyFromTheCallThatRanCleanup()
        {
            Node node = (Node)Ros2cs.CreateNode("contract_node_dispose_throw");
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.NodeFini, NativeLifecycleFault.FailAfterNativeCall, node));

            AggregateException error = Assert.Throws<AggregateException>(() => node.Dispose());
            AssertHasRclError(error);
            Assert.DoesNotThrow(() => node.Dispose());
            Assert.That(node.TryDispose(out _), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            Assert.That(plan.NativeCalls, Is.EqualTo(1));
        }

        [Test]
        public void TryRemoveNodeAfterCleanupErrorIsTerminalAndReleasesTheName()
        {
            INode node = Ros2cs.CreateNode("contract_remove_terminal");
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.NodeFini, NativeLifecycleFault.FailAfterNativeCall, node));

            Assert.That(Ros2cs.TryRemoveNode(node, out Exception first), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            AssertHasRclError(first);
            Assert.That(Ros2cs.TryRemoveNode(node, out Exception second), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            Assert.That(second, Is.SameAs(first));
            Assert.That(Ros2cs.RemoveNode(node), Is.True, "RemoveNode keeps its compatible return value");
            Assert.That(plan.NativeCalls, Is.EqualTo(1));

            INode replacement = Ros2cs.CreateNode("contract_remove_terminal");
            Assert.That(Ros2cs.TryRemoveNode(replacement, out _), Is.EqualTo(NativeReleaseResult.Succeeded));
        }

        [Test]
        public void RemoveNodeThrowsOnlyFromTheCallThatRanCleanup()
        {
            INode node = Ros2cs.CreateNode("contract_remove_throw");
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.NodeFini, NativeLifecycleFault.FailAfterNativeCall, node));

            Assert.Throws<AggregateException>(() => Ros2cs.RemoveNode(node));
            Assert.That(Ros2cs.RemoveNode(node), Is.True);
            Assert.That(plan.NativeCalls, Is.EqualTo(1));
        }

        [Test]
        public void TryRemoveNodeRejectsNullNode()
        {
            Assert.Throws<ArgumentNullException>(() => Ros2cs.TryRemoveNode(null, out _));
        }

        private sealed class NonGeneratedMessage : Message
        {
            public bool IsDisposed { get { return false; } }
            public void Dispose() { }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static void TriggerFailedNodeCreation()
        {
            Assert.Throws<InvalidNodeNameException>(() => Ros2cs.CreateNode("invalid node name"));
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static void TriggerFailedChildEntityInit(INode node)
        {
            Assert.Throws<RuntimeError>(() => node.CreatePublisher<std_msgs.msg.Int32>("invalid topic name"));
            Assert.Throws<RuntimeError>(() => node.CreateSubscription<std_msgs.msg.Int32>("invalid topic name", _ => { }));
            Assert.Throws<RuntimeError>(() => node.CreateClient<AddTwoInts_Request, AddTwoInts_Response>("invalid topic name"));
            Assert.Throws<RuntimeError>(() => node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                "invalid topic name",
                _ => new AddTwoInts_Response()));
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static void TriggerFailedChildEntityTypeSupport(INode node)
        {
            Assert.Catch<Exception>(() => node.CreatePublisher<NonGeneratedMessage>("valid_typesupport_fail_topic"));
            Assert.Catch<Exception>(() => node.CreateSubscription<NonGeneratedMessage>("valid_typesupport_fail_topic", _ => { }));
            Assert.Catch<Exception>(() => node.CreateClient<NonGeneratedMessage, NonGeneratedMessage>("valid_typesupport_fail_topic"));
            Assert.Catch<Exception>(() => node.CreateService<NonGeneratedMessage, NonGeneratedMessage>(
                "valid_typesupport_fail_topic",
                _ => new NonGeneratedMessage()));
        }

        [Test]
        public void FailedNodeCreationDisposesOptionsAndSuppressesFinalizer()
        {
            int nodeFiniCalls = 0;
            int nodeOptionsDisposeCalls = 0;
            NativeRclInterface.NodeDisposeOptionsType originalDisposeOptions = NativeRclInterface.rclcs_node_dispose_options;
            NativeLifecycleFaultInjection.Hook = (call, owner) =>
            {
                if (call == NativeLifecycleCall.NodeFini)
                {
                    Interlocked.Increment(ref nodeFiniCalls);
                }
                return NativeLifecycleFault.None;
            };
            NativeRclInterface.rclcs_node_dispose_options = options =>
            {
                Interlocked.Increment(ref nodeOptionsDisposeCalls);
                return originalDisposeOptions(options);
            };
            try
            {
                TriggerFailedNodeCreation();
                Assert.That(Volatile.Read(ref nodeOptionsDisposeCalls), Is.EqualTo(1));

                ForceFinalizerSweep();

                Assert.That(Volatile.Read(ref nodeFiniCalls), Is.Zero, "failed Node constructor must not run rcl_node_fini in finalizer");
                Assert.That(Volatile.Read(ref nodeOptionsDisposeCalls), Is.EqualTo(1));
            }
            finally
            {
                NativeRclInterface.rclcs_node_dispose_options = originalDisposeOptions;
                NativeLifecycleFaultInjection.Hook = null;
            }
        }

        [TestCase(true)]
        [TestCase(false)]
        public void FailedChildEntityCreationDisposesOptionsAndSuppressesFinalizers(bool failAtNativeInit)
        {
            INode node = Ros2cs.CreateNode(
                failAtNativeInit ? "contract_failed_child_init" : "contract_failed_child_typesupport");
            int publisherFiniCalls = 0;
            int subscriptionFiniCalls = 0;
            int clientFiniCalls = 0;
            int serviceFiniCalls = 0;
            int publisherOptionsDisposeCalls = 0;
            int subscriptionOptionsDisposeCalls = 0;
            int clientOptionsDisposeCalls = 0;
            int serviceOptionsDisposeCalls = 0;

            var originalPublisherFini = NativeRcl.rcl_publisher_fini;
            var originalSubscriptionFini = NativeRcl.rcl_subscription_fini;
            var originalClientFini = NativeRcl.rcl_client_fini;
            var originalServiceFini = NativeRcl.rcl_service_fini;
            var originalPublisherDisposeOptions = NativeRclInterface.rclcs_publisher_dispose_options;
            var originalSubscriptionDisposeOptions = NativeRclInterface.rclcs_subscription_dispose_options;
            var originalClientDisposeOptions = NativeRclInterface.rclcs_client_dispose_options;
            var originalServiceDisposeOptions = NativeRclInterface.rclcs_service_dispose_options;

            NativeRcl.rcl_publisher_fini = (ref rcl_publisher_t publisher, ref rcl_node_t ownerNode) =>
            {
                Interlocked.Increment(ref publisherFiniCalls);
                return originalPublisherFini(ref publisher, ref ownerNode);
            };
            NativeRcl.rcl_subscription_fini = (ref rcl_subscription_t subscription, ref rcl_node_t ownerNode) =>
            {
                Interlocked.Increment(ref subscriptionFiniCalls);
                return originalSubscriptionFini(ref subscription, ref ownerNode);
            };
            NativeRcl.rcl_client_fini = (ref rcl_client_t client, ref rcl_node_t ownerNode) =>
            {
                Interlocked.Increment(ref clientFiniCalls);
                return originalClientFini(ref client, ref ownerNode);
            };
            NativeRcl.rcl_service_fini = (ref rcl_service_t service, ref rcl_node_t ownerNode) =>
            {
                Interlocked.Increment(ref serviceFiniCalls);
                return originalServiceFini(ref service, ref ownerNode);
            };
            NativeRclInterface.rclcs_publisher_dispose_options = options =>
            {
                Interlocked.Increment(ref publisherOptionsDisposeCalls);
                originalPublisherDisposeOptions(options);
            };
            NativeRclInterface.rclcs_subscription_dispose_options = options =>
            {
                Interlocked.Increment(ref subscriptionOptionsDisposeCalls);
                return originalSubscriptionDisposeOptions(options);
            };
            NativeRclInterface.rclcs_client_dispose_options = options =>
            {
                Interlocked.Increment(ref clientOptionsDisposeCalls);
                originalClientDisposeOptions(options);
            };
            NativeRclInterface.rclcs_service_dispose_options = options =>
            {
                Interlocked.Increment(ref serviceOptionsDisposeCalls);
                originalServiceDisposeOptions(options);
            };

            try
            {
                if (failAtNativeInit)
                {
                    TriggerFailedChildEntityInit(node);
                }
                else
                {
                    TriggerFailedChildEntityTypeSupport(node);
                }

                Assert.That(Volatile.Read(ref publisherOptionsDisposeCalls), Is.EqualTo(1));
                Assert.That(Volatile.Read(ref subscriptionOptionsDisposeCalls), Is.EqualTo(1));
                Assert.That(Volatile.Read(ref clientOptionsDisposeCalls), Is.EqualTo(1));
                Assert.That(Volatile.Read(ref serviceOptionsDisposeCalls), Is.EqualTo(1));

                ForceFinalizerSweep();

                Assert.That(Volatile.Read(ref publisherFiniCalls), Is.Zero);
                Assert.That(Volatile.Read(ref subscriptionFiniCalls), Is.Zero);
                Assert.That(Volatile.Read(ref clientFiniCalls), Is.Zero);
                Assert.That(Volatile.Read(ref serviceFiniCalls), Is.Zero);
                Assert.That(Volatile.Read(ref publisherOptionsDisposeCalls), Is.EqualTo(1));
                Assert.That(Volatile.Read(ref subscriptionOptionsDisposeCalls), Is.EqualTo(1));
                Assert.That(Volatile.Read(ref clientOptionsDisposeCalls), Is.EqualTo(1));
                Assert.That(Volatile.Read(ref serviceOptionsDisposeCalls), Is.EqualTo(1));
                GC.KeepAlive(node);
            }
            finally
            {
                NativeRcl.rcl_publisher_fini = originalPublisherFini;
                NativeRcl.rcl_subscription_fini = originalSubscriptionFini;
                NativeRcl.rcl_client_fini = originalClientFini;
                NativeRcl.rcl_service_fini = originalServiceFini;
                NativeRclInterface.rclcs_publisher_dispose_options = originalPublisherDisposeOptions;
                NativeRclInterface.rclcs_subscription_dispose_options = originalSubscriptionDisposeOptions;
                NativeRclInterface.rclcs_client_dispose_options = originalClientDisposeOptions;
                NativeRclInterface.rclcs_service_dispose_options = originalServiceDisposeOptions;
                node.Dispose();
            }
        }
    }
}
