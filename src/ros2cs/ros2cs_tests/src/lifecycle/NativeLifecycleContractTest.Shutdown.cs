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
using System.Linq;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class NativeLifecycleContractTest
    {
        [Test]
        public void RclShutdownRejectionIsRetryableAndBlocksInit()
        {
            Node node = (Node)Ros2cs.CreateNode("contract_shutdown_retryable");
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.Shutdown, NativeLifecycleFault.RejectBeforeNativeCall));

            Assert.That(Ros2cs.TryShutdown(out Exception error), Is.EqualTo(NativeReleaseResult.RetryableFailure));
            Assert.That(error, Is.InstanceOf<AggregateException>());
            Assert.That(Ros2cs.Ok(), Is.False);
            Assert.That(node.IsDisposed, Is.True, "nodes are released before rcl_shutdown");
            Assert.Throws<NotInitializedException>(() => Ros2cs.CreateNode("contract_shutdown_retryable_new"));
            Assert.Throws<InvalidOperationException>(() => Ros2cs.Init(), "the context is still owned");

            Assert.That(Ros2cs.TryShutdown(out Exception resumed), Is.EqualTo(NativeReleaseResult.Succeeded));
            Assert.That(resumed, Is.Null);
            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.AlreadyReleased));
            Assert.That(plan.NativeCalls, Is.EqualTo(1));

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
        }

        [Test]
        public void RmwShutdownErrorStaysInResultWhenLaterCallSucceeds()
        {
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.Shutdown, NativeLifecycleFault.FailBeforeNativeCall));

            Assert.That(Ros2cs.TryShutdown(out Exception first), Is.EqualTo(NativeReleaseResult.RetryableFailure));
            AssertHasRclError(first);
            Assert.Throws<InvalidOperationException>(() => Ros2cs.Init(), "the context is still owned");

            Assert.That(Ros2cs.TryShutdown(out Exception completed), Is.EqualTo(NativeReleaseResult.TerminalFailure),
                "a later successful rcl_shutdown must not erase the earlier error");
            AssertHasRclError(completed);
            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            Assert.That(plan.NativeCalls, Is.EqualTo(1));

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
        }

        [Test]
        public void RclShutdownThatRanButReportedErrorResumesAndKeepsTheError()
        {
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.Shutdown, NativeLifecycleFault.FailAfterNativeCall));

            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.RetryableFailure));
            // The second rcl_shutdown returns RCL_RET_ALREADY_SHUTDOWN, which completes the step.
            Assert.That(Ros2cs.TryShutdown(out Exception resumed), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            AssertHasRclError(resumed);
            Assert.That(plan.NativeCalls, Is.EqualTo(2));

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
        }

        [Test]
        public void ShutdownReenteredFromLoggerCallbackCannotOverwriteTerminalFailure()
        {
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.ContextFini, NativeLifecycleFault.FailAfterNativeCall));
            LogLevel previousLevel = Ros2csLogger.LogLevel;
            NativeReleaseResult? innerResult = null;
            Exception innerError = null;
            NativeReleaseResult outerResult;
            Exception outerError;
            try
            {
                Ros2csLogger.LogLevel = LogLevel.INFO;
                Ros2csLogger.SetCallback(LogLevel.INFO, message =>
                {
                    if (innerResult == null && ((string)message).Contains("Ros2cs shutdown"))
                    {
                        innerResult = Ros2cs.TryShutdown(out innerError);
                    }
                });

                outerResult = Ros2cs.TryShutdown(out outerError);
            }
            finally
            {
                Ros2csLogger.SetCallback(LogLevel.INFO, null);
                Ros2csLogger.LogLevel = previousLevel;
            }

            Assert.That(innerResult, Is.EqualTo(NativeReleaseResult.RetryableFailure),
                "a reentrant call must not run the shutdown");
            Assert.That(((AggregateException)innerError).InnerExceptions.OfType<InvalidOperationException>(), Is.Not.Empty);
            Assert.That(outerResult, Is.EqualTo(NativeReleaseResult.TerminalFailure));
            AssertHasRclError(outerError);
            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            Assert.That(plan.NativeCalls, Is.EqualTo(1));
        }

        [Test]
        public void ContextFiniRejectionIsRetryable()
        {
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.ContextFini, NativeLifecycleFault.RejectBeforeNativeCall));

            Assert.That(Ros2cs.TryShutdown(out Exception error), Is.EqualTo(NativeReleaseResult.RetryableFailure));
            Assert.That(error, Is.InstanceOf<AggregateException>());
            Assert.Throws<InvalidOperationException>(() => Ros2cs.Init());

            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.Succeeded));
            Assert.That(plan.NativeCalls, Is.EqualTo(1), "only the resumed attempt ran rcl_context_fini");

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
        }

        [Test]
        public void ContextCleanupErrorIsTerminalStickyAndAllowsInit()
        {
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.ContextFini, NativeLifecycleFault.FailAfterNativeCall));

            Assert.That(Ros2cs.TryShutdown(out Exception first), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            AssertHasRclError(first);
            Assert.That(Ros2cs.Ok(), Is.False);

            Assert.That(Ros2cs.TryShutdown(out Exception second), Is.EqualTo(NativeReleaseResult.TerminalFailure),
                "a later call must not report AlreadyReleased after a failed shutdown");
            Assert.That(second, Is.SameAs(first));
            Assert.DoesNotThrow(() => Ros2cs.Shutdown(), "only the call that ran cleanup throws");
            Assert.That(plan.NativeCalls, Is.EqualTo(1), "a cleaned-up context must never be finalized again");

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.Succeeded));
        }

        [Test]
        public void ShutdownThrowsOnRetryableFailureThenCompletes()
        {
            Install(new FaultPlan(NativeLifecycleCall.Shutdown, NativeLifecycleFault.RejectBeforeNativeCall));

            Assert.Throws<AggregateException>(() => Ros2cs.Shutdown());
            Assert.DoesNotThrow(() => Ros2cs.Shutdown());
            Assert.That(Ros2cs.Ok(), Is.False);
            Assert.DoesNotThrow(() => Ros2cs.Shutdown());

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
        }

        [Test]
        public void ShutdownReportsNodeCleanupErrorAsTerminal()
        {
            INode node = Ros2cs.CreateNode("contract_shutdown_node_terminal");
            FaultPlan plan = Install(new FaultPlan(
                NativeLifecycleCall.NodeFini, NativeLifecycleFault.FailAfterNativeCall, node));

            Assert.That(Ros2cs.TryShutdown(out Exception error), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            AssertHasRclError(error);
            Assert.That(node.IsDisposed, Is.True);
            Assert.That(Ros2cs.TryRemoveNode(node, out _), Is.EqualTo(NativeReleaseResult.TerminalFailure));
            Assert.That(plan.NativeCalls, Is.EqualTo(1));

            Ros2cs.Init();
            Assert.That(Ros2cs.Ok(), Is.True);
        }

        [Test]
        public void ShutdownKeepsTerminalErrorsFromEarlierAttempts()
        {
            INode node = Ros2cs.CreateNode("contract_shutdown_mixed");
            Install(new FaultPlan(
                NativeLifecycleCall.NodeFini, NativeLifecycleFault.FailAfterNativeCall, node));
            FaultPlan shutdownPlan = new FaultPlan(
                NativeLifecycleCall.Shutdown, NativeLifecycleFault.RejectBeforeNativeCall);
            Func<NativeLifecycleCall, object, NativeLifecycleFault> nodeHook = NativeLifecycleFaultInjection.Hook;
            NativeLifecycleFaultInjection.Hook = (call, owner) =>
                call == NativeLifecycleCall.Shutdown ? shutdownPlan.Decide(call, owner) : nodeHook(call, owner);

            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.RetryableFailure));
            Assert.That(Ros2cs.TryShutdown(out Exception completed), Is.EqualTo(NativeReleaseResult.TerminalFailure),
                "the node cleanup error from the first attempt belongs to the completed shutdown");
            AssertHasRclError(completed);
        }

        [Test]
        public void TryShutdownAfterCompletedShutdownIsAlreadyReleased()
        {
            Assert.That(Ros2cs.TryShutdown(out _), Is.EqualTo(NativeReleaseResult.Succeeded));
            Assert.That(Ros2cs.TryShutdown(out Exception error), Is.EqualTo(NativeReleaseResult.AlreadyReleased));
            Assert.That(error, Is.Null);
        }
    }
}
