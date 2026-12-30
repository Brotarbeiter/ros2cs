// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Modifications by Jianbin Liu:
// - Split logger, string utility, direct-spin fallback, handle and exception tests from Ros2csCommonTest.cs.

using System;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class Ros2csCommonTest
    {
        [Test]
        public void LoggerCallbackExceptionDoesNotEscapeLogCall()
        {
            Ros2csLogger.SetCallback(LogLevel.INFO, _ => throw new InvalidOperationException("expected test callback failure"));

            Assert.DoesNotThrow(() => Ros2csLogger.GetInstance().LogInfo("callback failure should be isolated"));
        }

        [Test]
        public void LoggerCallbackExceptionInvokesRegisteredExceptionHandler()
        {
            var expectedException = new InvalidOperationException("expected callback failure");
            int handlerCalls = 0;
            LogLevel? observedLevel = null;
            object observedMessage = null;
            Exception observedException = null;

            Ros2csLogger.SetCallback(LogLevel.INFO, _ => throw expectedException);
            Ros2csLogger.SetCallbackExceptionHandler((level, message, exception) =>
            {
                handlerCalls++;
                observedLevel = level;
                observedMessage = message;
                observedException = exception;
            });

            Assert.DoesNotThrow(() => Ros2csLogger.GetInstance().LogInfo("callback failure should notify handler"));

            Assert.That(handlerCalls, Is.EqualTo(1));
            Assert.That(observedLevel, Is.EqualTo(LogLevel.INFO));
            Assert.That(observedMessage, Is.EqualTo("[ROS2CS] callback failure should notify handler"));
            Assert.That(observedException, Is.SameAs(expectedException));

            Ros2csLogger.SetCallbackExceptionHandler((_, _, _) => throw new InvalidOperationException("handler failure"));
            Assert.DoesNotThrow(() => Ros2csLogger.GetInstance().LogInfo("failing handler must also be isolated"));
        }

        [Test]
        public void LoggerCallbackReentrancyAllowsShallowNestingAndCapsInfiniteRecursion()
        {
            var observedMessages = new System.Collections.Generic.List<string>();
            Ros2csLogger.SetCallback(LogLevel.INFO, message =>
            {
                string text = (string)message;
                observedMessages.Add(text);
                if (text == "[ROS2CS] outer")
                {
                    Ros2csLogger.GetInstance().LogInfo("inner");
                }
            });

            Ros2csLogger.GetInstance().LogInfo("outer");
            Assert.That(observedMessages, Is.EqualTo(new[] { "[ROS2CS] outer", "[ROS2CS] inner" }));

            int recursiveCalls = 0;
            Ros2csLogger.SetCallback(LogLevel.INFO, _ =>
            {
                recursiveCalls++;
                Ros2csLogger.GetInstance().LogInfo("recursive");
            });

            Assert.DoesNotThrow(() => Ros2csLogger.GetInstance().LogInfo("seed"));
            Assert.That(recursiveCalls, Is.GreaterThan(1).And.LessThanOrEqualTo(16));

            string afterMessage = null;
            Ros2csLogger.SetCallback(LogLevel.INFO, message => afterMessage = (string)message);
            Ros2csLogger.GetInstance().LogInfo("after");
            Assert.That(afterMessage, Is.EqualTo("[ROS2CS] after"));
        }

        [Test]
        public void UtilsPtrToStringDecodesUtf8AndHandlesNullAndEmpty()
        {
            Assert.That(Utils.PtrToString(IntPtr.Zero), Is.Null);

            byte[] emptyBytes = { 0 };
            IntPtr emptyPtr = Marshal.AllocHGlobal(emptyBytes.Length);
            try
            {
                Marshal.Copy(emptyBytes, 0, emptyPtr, emptyBytes.Length);
                Assert.That(Utils.PtrToString(emptyPtr), Is.EqualTo(String.Empty));
            }
            finally
            {
                Marshal.FreeHGlobal(emptyPtr);
            }

            byte[] utf8 = Encoding.UTF8.GetBytes(MessagesTest.NonAsciiText);
            byte[] terminated = new byte[utf8.Length + 1];
            Array.Copy(utf8, terminated, utf8.Length);
            IntPtr textPtr = Marshal.AllocHGlobal(terminated.Length);
            try
            {
                Marshal.Copy(terminated, 0, textPtr, terminated.Length);
                Assert.That(Utils.PtrToString(textPtr), Is.EqualTo(MessagesTest.NonAsciiText));
            }
            finally
            {
                Marshal.FreeHGlobal(textPtr);
            }
        }

        [Test]
        public void FilteredDebugFactoryIsNotEvaluated()
        {
            Ros2csLogger.LogLevel = LogLevel.INFO;
            bool factoryEvaluated = false;

            Ros2csLogger.GetInstance().LogDebug(() =>
            {
                factoryEvaluated = true;
                return "debug message";
            });

            Assert.That(factoryEvaluated, Is.False);
        }

        [Test]
        public void EnabledDebugFactoryIsEvaluated()
        {
            string callbackMessage = null;
            Ros2csLogger.SetCallback(LogLevel.DEBUG, message => callbackMessage = (string)message);

            Ros2csLogger.GetInstance().LogDebug(() => "debug message");

            Assert.That(callbackMessage, Is.EqualTo("[ROS2CS] debug message"));
        }

        [Test]
        public void DirectSpinFallbackIsReportedOnceAsInformation()
        {
            string previousSpinFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
            int informationCount = 0;
            int warningCount = 0;
            string informationMessage = null;
            Ros2csLogger.SetCallback(LogLevel.INFO, message =>
            {
                string text = (string)message;
                if (text.Contains("using direct spin fallback without rcl_wait"))
                {
                    informationCount++;
                    informationMessage = text;
                }
            });
            Ros2csLogger.SetCallback(LogLevel.WARNING, _ => warningCount++);

            try
            {
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "direct");
                Ros2cs.Init();
                INode node = Ros2cs.CreateNode("direct_spin_fallback_log_test_node");
                node.CreateSubscription<std_msgs.msg.Int32>(
                    "direct_spin_fallback_log_test_topic",
                    _ => { });

                Assert.That(Ros2cs.SpinOnce(node, 0.01), Is.True);
                Assert.That(Ros2cs.SpinOnce(node, 0.01), Is.True);
                Assert.That(informationCount, Is.EqualTo(1));
                Assert.That(warningCount, Is.Zero);
                StringAssert.Contains("using direct spin fallback without rcl_wait", informationMessage);
            }
            finally
            {
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousSpinFallback);
            }
        }

        [Test]
        public void DirectSpinFallbackLoggerReentryPreservesOuterSnapshot()
        {
            string previousSpinFallback = Environment.GetEnvironmentVariable("ROS2CS_SPIN_FALLBACK");
            int outerCallbackCount = 0;
            int innerCallbackCount = 0;
            int loggerReentryCount = 0;
            INode warmupNode = null;
            INode outerNode = null;
            INode innerNode = null;

            try
            {
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }

                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "direct");
                Ros2cs.Init();
                warmupNode = Ros2cs.CreateNode("direct_spin_logger_warmup_node");
                warmupNode.CreateSubscription<std_msgs.msg.Int32>(
                    "direct_spin_logger_warmup_topic",
                    _ => { });
                Ros2cs.SpinOnce(warmupNode, 0.0);
                Ros2cs.Shutdown();

                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", "direct");
                Ros2cs.Init();
                outerNode = Ros2cs.CreateNode("direct_spin_logger_outer_node");
                innerNode = Ros2cs.CreateNode("direct_spin_logger_inner_node");
                using var firstOuterPublisher =
                    outerNode.CreatePublisher<std_msgs.msg.Int32>("direct_spin_logger_outer_topic");
                using var secondOuterPublisher =
                    outerNode.CreatePublisher<std_msgs.msg.Int32>("direct_spin_logger_outer_topic_two");
                using var innerPublisher =
                    innerNode.CreatePublisher<std_msgs.msg.Int32>("direct_spin_logger_inner_topic");

                outerNode.CreateSubscription<std_msgs.msg.Int32>(
                    "direct_spin_logger_outer_topic",
                    _ => Interlocked.Increment(ref outerCallbackCount));
                outerNode.CreateSubscription<std_msgs.msg.Int32>(
                    "direct_spin_logger_outer_topic_two",
                    _ => Interlocked.Increment(ref outerCallbackCount));
                innerNode.CreateSubscription<std_msgs.msg.Int32>(
                    "direct_spin_logger_inner_topic",
                    _ => Interlocked.Increment(ref innerCallbackCount));

                Assert.That(
                    SpinWait.SpinUntil(
                        () => firstOuterPublisher.GetSubscriptionCountForTests() > 0 &&
                              secondOuterPublisher.GetSubscriptionCountForTests() > 0 &&
                              innerPublisher.GetSubscriptionCountForTests() > 0,
                        EndpointDiscoveryTimeout),
                    Is.True,
                    "DDS publishers did not match logger reentry subscriptions");

                using var firstOuterMessage = new std_msgs.msg.Int32();
                using var secondOuterMessage = new std_msgs.msg.Int32();
                using var innerMessage = new std_msgs.msg.Int32();
                firstOuterPublisher.Publish(firstOuterMessage);
                secondOuterPublisher.Publish(secondOuterMessage);
                innerPublisher.Publish(innerMessage);
                Thread.Sleep(TimeSpan.FromMilliseconds(100));

                Ros2csLogger.SetCallback(LogLevel.INFO, message =>
                {
                    string text = (string)message;
                    if (text.Contains("using direct spin fallback without rcl_wait") &&
                        Interlocked.Exchange(ref loggerReentryCount, 1) == 0)
                    {
                        for (int attempt = 0;
                             attempt < 20 && Volatile.Read(ref innerCallbackCount) == 0;
                             attempt++)
                        {
                            Ros2cs.SpinOnce(innerNode, 0.0);
                            Thread.Sleep(5);
                        }
                    }
                });

                bool spinResult = false;
                Assert.DoesNotThrow(() => spinResult = Ros2cs.SpinOnce(outerNode, 0.0));
                Assert.That(spinResult, Is.True);
                for (int attempt = 0;
                     attempt < 20 && Volatile.Read(ref outerCallbackCount) < 2;
                     attempt++)
                {
                    Assert.DoesNotThrow(() => Ros2cs.SpinOnce(outerNode, 0.0));
                    Thread.Sleep(5);
                }
                Assert.That(outerCallbackCount, Is.EqualTo(2));
                Assert.That(innerCallbackCount, Is.EqualTo(1));
                Assert.That(loggerReentryCount, Is.EqualTo(1));
            }
            finally
            {
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }
                Environment.SetEnvironmentVariable("ROS2CS_SPIN_FALLBACK", previousSpinFallback);
            }
        }

        /// <summary>Ensures the finalizer does not invoke a native loader unload.</summary>
        [Test]
        public void NativeLibraryHandleFinalizerNeverInvokesNativeUnload()
        {
            var loader = new RecordingDllLoadUtils();
            WeakReference handleReference = CreateUnreleasedNativeLibraryHandle(loader);

            for (int attempt = 0; handleReference.IsAlive && attempt < 3; attempt++)
            {
                GC.Collect();
                GC.WaitForPendingFinalizers();
                GC.Collect();
            }

            Assert.That(handleReference.IsAlive, Is.False);
            Assert.That(loader.FreeLibraryCalls, Is.EqualTo(0));
            GC.KeepAlive(loader);
        }

        /// <summary>Ensures repeated explicit disposal unloads through the loader exactly once.</summary>
        [Test]
        public void NativeLibraryHandleExplicitDisposeInvokesNativeUnloadExactlyOnce()
        {
            var loader = new RecordingDllLoadUtils();
            var handle = NativeLibraryHandle.FromHandle(loader, new IntPtr(1));

            handle.Dispose();
            handle.Dispose();

            Assert.That(loader.FreeLibraryCalls, Is.EqualTo(1));
        }

        [Test]
        public void BenchmarkDisposeIsIdempotent()
        {
            // Simulates repeated cleanup paths around tight benchmark scopes and process shutdown.
            var benchmark = new Benchmark("common-test");

            benchmark.Dispose();
            benchmark.Dispose();

            Assert.That(benchmark.IsDisposed, Is.True);
        }

        [Test]
        public void UnsatisfiedLinkErrorIsCaughtByBaseException()
        {
            var exception = new UnsatisfiedLinkError("missing native library");

            Assert.That(exception, Is.InstanceOf<UnsatisfiedLinkException>());
            Assert.That(exception.Message, Is.EqualTo("missing native library"));
        }
    }
}
