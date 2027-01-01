// Copyright (c) 2026 Jianbin Liu.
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
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;

namespace ROS2.Test
{
    [TestFixture]
    public class GuardConditionTest
    {
        private static readonly TimeSpan WaitActiveTimeout = TimeSpan.FromSeconds(5);
        private static readonly TimeSpan FastInterruptBudget = TimeSpan.FromMilliseconds(1500);

        [TearDown]
        public void TearDown()
        {
            if (Ros2cs.Ok())
            {
                Ros2cs.Shutdown();
            }
        }

        [Test]
        public void CreateGuardConditionRequiresInit()
        {
            if (Ros2cs.Ok())
            {
                Ros2cs.Shutdown();
            }
            Assert.Throws<InvalidOperationException>(() => Ros2cs.CreateGuardCondition());

            Ros2cs.Init();
            using (var gc = Ros2cs.CreateGuardCondition())
            {
                Assert.That(gc.IsDisposed, Is.False);
            }
            Ros2cs.Shutdown();
            Assert.Throws<InvalidOperationException>(() => Ros2cs.CreateGuardCondition());
        }

        [Test]
        public void GuardConditionTriggerDisposeAndConcurrentRaceSafety()
        {
            Ros2cs.Init();
            var gc = Ros2cs.CreateGuardCondition();
            Assert.DoesNotThrow(() => gc.Trigger());
            Assert.That(gc.TryTrigger(), Is.True);
            gc.Dispose();
            Assert.That(gc.IsDisposed, Is.True);
            Assert.DoesNotThrow(() => gc.Dispose());
            Assert.Throws<ObjectDisposedException>(() => gc.Trigger());
            Assert.That(gc.TryTrigger(), Is.False);

            // Race concurrent TryTrigger calls against Dispose to guard the rcl_trigger/rcl_fini boundary.
            for (int iteration = 0; iteration < 20; iteration++)
            {
                var raced = Ros2cs.CreateGuardCondition();
                using var start = new ManualResetEventSlim(false);
                Task[] triggers = new Task[4];
                for (int t = 0; t < triggers.Length; t++)
                {
                    triggers[t] = Task.Run(() =>
                    {
                        start.Wait();
                        for (int k = 0; k < 200; k++)
                        {
                            raced.TryTrigger();
                        }
                    });
                }
                start.Set();
                Thread.Yield();
                raced.Dispose();
                Assert.That(Task.WaitAll(triggers, TimeSpan.FromSeconds(5)), Is.True);
                Assert.That(raced.IsDisposed, Is.True);
            }
        }

        [Test]
        public void ShutdownDisposesUndisposedGuardConditions()
        {
            Ros2cs.Init();
            var gc = Ros2cs.CreateGuardCondition();
            Assert.That(gc.IsDisposed, Is.False);
            Ros2cs.Shutdown();
            Assert.That(gc.IsDisposed, Is.True);
            Assert.That(gc.TryTrigger(), Is.False);
        }

        [Test]
        public void WakeSpinAndShutdownInterruptWaitSetSpinOnceImmediately()
        {
            RunWakeAndShutdownTest("waitset");
        }

        [Test]
        public void WakeSpinAndShutdownInterruptDirectSpinFallbackImmediately()
        {
            RunWakeAndShutdownTest("direct");
        }

        private static void RunWakeAndShutdownTest(string spinMode)
        {
            string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
            if (Ros2cs.Ok())
            {
                Ros2cs.Shutdown();
            }
            Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", spinMode);
            try
            {
                Ros2cs.Init();
                using var node = Ros2cs.CreateNode("guard_wake_" + Guid.NewGuid().ToString("N"));
                node.CreateSubscription<std_msgs.msg.Int32>("guard_wake_topic_" + Guid.NewGuid().ToString("N"), _ => { });

                // WakeSpin interrupts a 5-second wait promptly without shutting down Ros2cs.
                Task<bool> wakeTask = Task.Run(() => Ros2cs.SpinOnce(node, 5.0));
                Assert.That(SpinWait.SpinUntil(() => Ros2cs.IsSpinActiveForTests, WaitActiveTimeout), Is.True);
                var wakeWatch = Stopwatch.StartNew();
                Ros2cs.WakeSpin();
                Assert.That(wakeTask.Wait(FastInterruptBudget), Is.True, "WakeSpin did not interrupt " + spinMode + " spin promptly");
                wakeWatch.Stop();
                Assert.That(wakeTask.Result, Is.True);
                Assert.That(wakeWatch.Elapsed, Is.LessThan(FastInterruptBudget));

                // Shutdown interrupts a 5-second wait promptly via WakeSpin before acquiring waitSetMutex.
                Task<bool> shutdownSpinTask = Task.Run(() => Ros2cs.SpinOnce(node, 5.0));
                Assert.That(SpinWait.SpinUntil(() => Ros2cs.IsSpinActiveForTests, WaitActiveTimeout), Is.True);
                var shutdownWatch = Stopwatch.StartNew();
                Ros2cs.Shutdown();
                shutdownWatch.Stop();
                Assert.That(shutdownSpinTask.Wait(FastInterruptBudget), Is.True, "Shutdown did not interrupt " + spinMode + " spin promptly");
                Assert.That(shutdownWatch.Elapsed, Is.LessThan(FastInterruptBudget));
            }
            finally
            {
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousFallback);
            }
        }

        [Test]
        public void WaitSetRegistersAndCompactsReadyGuardCondition()
        {
            string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
            if (Ros2cs.Ok())
            {
                Ros2cs.Shutdown();
            }
            Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "waitset");
            try
            {
                Ros2cs.Init();
                WaitSet waitSet = Ros2cs.GetWaitSetForTests();
                using var gc = Ros2cs.CreateGuardCondition();

                waitSet.Resize(0, 0, 0, 1, 0, 0, 0);
                Assert.That(waitSet.GuardConditionCount, Is.EqualTo(1UL));
                Assert.That(waitSet.TryAddGuardCondition(gc, out ulong index), Is.EqualTo(AddResult.SUCCESS));
                Assert.That(index, Is.EqualTo(0UL));
                Assert.That(waitSet.Wait(TimeSpan.FromMilliseconds(50)), Is.False);

                waitSet.Resize(0, 0, 0, 1, 0, 0, 0);
                Assert.That(waitSet.TryAddGuardCondition(gc, out _), Is.EqualTo(AddResult.SUCCESS));
                gc.Trigger();
                Assert.That(waitSet.Wait(TimeSpan.FromSeconds(2)), Is.True);

                GuardCondition[] ready = { gc };
                Assert.That(waitSet.CompactReady(ready, 1, WaitSetEntityKind.GuardCondition), Is.EqualTo(1));
                Assert.That(ReferenceEquals(ready[0], gc), Is.True);
            }
            finally
            {
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousFallback);
            }
        }

        [Test]
        public void WakeSpinAndShutdownInterruptEmptyNodeSpin()
        {
            Ros2cs.Init();
            using var emptyNode = Ros2cs.CreateNode("guard_empty_" + Guid.NewGuid().ToString("N"));
            // Preserve the existing contract that SpinOnce returns false when no entities exist.
            Assert.That(Ros2cs.SpinOnce(emptyNode, 0.05), Is.False);

            // WakeSpin must wake an idle single-node Spin() thread promptly while Ros2cs stays live.
            // Observe re-entry into SpinOnce via SpinSnapshotReadyHookForTests rather than DDS delivery
            // so direct-spin mode (Lyrical default) cannot stall on a 5 s wait before matching completes.
            using var firstEmptySpin = new ManualResetEventSlim(false);
            using var wokeIntoSpin = new ManualResetEventSlim(false);
            int armed = 0;
            Ros2cs.SpinSnapshotReadyHookForTests = () =>
            {
                firstEmptySpin.Set();
                if (Volatile.Read(ref armed) == 1)
                {
                    wokeIntoSpin.Set();
                }
            };
            try
            {
                Task singleSpinTask = Task.Run(() => Ros2cs.Spin(emptyNode, 5.0));
                Assert.That(firstEmptySpin.Wait(WaitActiveTimeout), Is.True, "Spin() did not enter SpinOnce");
                Thread.Sleep(150);
                Volatile.Write(ref armed, 1);
                var wakeWatch = Stopwatch.StartNew();
                Ros2cs.WakeSpin();
                Assert.That(wokeIntoSpin.Wait(FastInterruptBudget), Is.True, "WakeSpin did not wake idle empty-node Spin() promptly");
                wakeWatch.Stop();
                Assert.That(wakeWatch.Elapsed, Is.LessThan(FastInterruptBudget));
                Ros2cs.Shutdown();
                Assert.That(singleSpinTask.Wait(FastInterruptBudget), Is.True);
            }
            finally
            {
                Ros2cs.SpinSnapshotReadyHookForTests = null;
            }

            // Shutdown must also interrupt an idle multi-node Spin() thread promptly.
            Ros2cs.Init();
            using var emptyMultiNode = Ros2cs.CreateNode("guard_empty_multi_" + Guid.NewGuid().ToString("N"));
            var nodes = new List<INode> { emptyMultiNode };
            using var firstMultiSpin = new ManualResetEventSlim(false);
            Ros2cs.SpinSnapshotReadyHookForTests = () => firstMultiSpin.Set();
            try
            {
                Task multiSpinTask = Task.Run(() => Ros2cs.Spin(nodes, 5.0));
                Assert.That(firstMultiSpin.Wait(WaitActiveTimeout), Is.True, "multi-node Spin() did not enter SpinOnce");
                Thread.Sleep(50);
                var shutdownWatch = Stopwatch.StartNew();
                Ros2cs.Shutdown();
                Assert.That(multiSpinTask.Wait(FastInterruptBudget), Is.True, "Shutdown did not wake idle multi-node Spin() promptly");
                shutdownWatch.Stop();
                Assert.That(shutdownWatch.Elapsed, Is.LessThan(FastInterruptBudget));
            }
            finally
            {
                Ros2cs.SpinSnapshotReadyHookForTests = null;
            }
        }

        [Test]
        public void WakeSpinBeforeSpinOnceRetainsSignalAndGuardWaitDisposeRaceIsSafe()
        {
            string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
            if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
            Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "waitset");
            try
            {
                Ros2cs.Init();
                using var node = Ros2cs.CreateNode("guard_retain_" + Guid.NewGuid().ToString("N"));
                node.CreateSubscription<std_msgs.msg.Int32>("guard_retain_t_" + Guid.NewGuid().ToString("N"), _ => { });
                Ros2cs.WakeSpin();
                var retainWatch = Stopwatch.StartNew();
                Assert.That(Ros2cs.SpinOnce(node, 5.0), Is.True);
                retainWatch.Stop();
                Assert.That(retainWatch.Elapsed, Is.LessThan(FastInterruptBudget));

                // Race GuardCondition disposal against WaitSet.Wait under waitSetMutex synchronization.
                WaitSet waitSet = Ros2cs.GetWaitSetForTests();
                var gc = Ros2cs.CreateGuardCondition();
                Assert.That(Ros2cs.TryEnterWaitSetMutex(true), Is.True);
                Task disposeTask;
                try
                {
                    waitSet.Resize(0, 0, 0, 1, 0, 0, 0);
                    Assert.That(waitSet.TryAddGuardCondition(gc, out _), Is.EqualTo(AddResult.SUCCESS));
                    disposeTask = Task.Run(() => gc.Dispose());
                    Assert.That(disposeTask.Wait(50), Is.False, "GuardCondition.Dispose must wait for waitSetMutex");
                    Assert.That(waitSet.Wait(TimeSpan.FromMilliseconds(50)), Is.False);
                }
                finally
                {
                    Ros2cs.ExitWaitSetMutex();
                }
                Assert.That(disposeTask.Wait(WaitActiveTimeout), Is.True);
                Assert.That(gc.IsDisposed, Is.True);
            }
            finally
            {
                if (Ros2cs.Ok()) { Ros2cs.Shutdown(); }
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousFallback);
            }
        }

        [Test]
        public void SpinOnceReturnsFalseImmediatelyIfAllEntitiesDisposedBeforeRegistration()
        {
            string previousFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
            if (Ros2cs.Ok())
            {
                Ros2cs.Shutdown();
            }
            Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "waitset");
            try
            {
                Ros2cs.Init();
                using var node = Ros2cs.CreateNode("guard_empty_reg_" + Guid.NewGuid().ToString("N"));
                var subscription = node.CreateSubscription<std_msgs.msg.Int32>(
                    "guard_empty_reg_topic_" + Guid.NewGuid().ToString("N"), _ => { });
                Ros2cs.SpinSnapshotReadyHookForTests = () => subscription.Dispose();

                var watch = Stopwatch.StartNew();
                bool waited = Ros2cs.SpinOnce(node, 5.0);
                watch.Stop();

                Assert.That(waited, Is.False);
                Assert.That(watch.Elapsed, Is.LessThan(FastInterruptBudget));
            }
            finally
            {
                Ros2cs.SpinSnapshotReadyHookForTests = null;
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousFallback);
            }
        }
    }
}
