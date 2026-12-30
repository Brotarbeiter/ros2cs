// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Modifications by Jianbin Liu:
// - Split typesupport backend preload and lock-reentry tests from Ros2csCommonTest.cs.

using System;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class Ros2csCommonTest
    {
        [Test]
        public void TypeSupportBackendMapFollowsTheRmwDispatch()
        {
            Assert.That(TypeSupportBackends.GetBackendLibraryName("rmw_fastrtps_cpp", "pkg"), Is.EqualTo("pkg__rosidl_typesupport_fastrtps_c"));
            Assert.That(TypeSupportBackends.GetBackendLibraryName("rmw_zenoh_cpp", "pkg"), Is.EqualTo("pkg__rosidl_typesupport_fastrtps_c"));
            Assert.That(TypeSupportBackends.GetBackendLibraryName("rmw_fastrtps_dynamic_cpp", "pkg"), Is.Null);
            Assert.That(TypeSupportBackends.GetBackendLibraryName("rmw_cyclonedds_cpp", "pkg"), Is.Null);
            Assert.That(TypeSupportBackends.GetBackendLibraryName("rmw_unknown", "pkg"), Is.Null);
        }

        [Test]
        public void WindowsTypeSupportPrepareLetsABareNameLoadFindABackendInARegisteredLongDirectory()
        {
            RequireWindows();
            const string package = "ros2cs_w2_backend_fixture";
            const string fileName = package + "__rosidl_typesupport_fastrtps_c.dll";
            string directory = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.Directory, "backend"), fileName);
            Assert.That(Path.Combine(directory, fileName).Length, Is.GreaterThan(300));
            Assert.That(TestNativeMethods.GetModuleHandleW(fileName), Is.EqualTo(IntPtr.Zero));
            GlobalVariables.RegisterNativeLibraryDirectory(directory);

            WithRmwImplementation("rmw_fastrtps_cpp", () => TypeSupportBackends.Prepare(package));

            IntPtr byName = TestNativeMethods.LoadLibraryW(fileName);
            try
            {
                Assert.That(byName, Is.Not.EqualTo(IntPtr.Zero));
                AssertModulePath(byName, Path.Combine(directory, fileName));
            }
            finally
            {
                TestNativeMethods.FreeLibrary(byName);
            }
        }

        [Test]
        public void WindowsTypeSupportPrepareLoadsNothingForAnRmwWithoutBackend()
        {
            RequireWindows();
            const string package = "ros2cs_w2_cyclone_fixture";
            const string fileName = package + "__rosidl_typesupport_fastrtps_c.dll";
            GlobalVariables.RegisterNativeLibraryDirectory(
                PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "cyclone"), fileName));

            WithRmwImplementation("rmw_cyclonedds_cpp", () => TypeSupportBackends.Prepare(package));

            Assert.That(TestNativeMethods.GetModuleHandleW(fileName), Is.EqualTo(IntPtr.Zero));
        }

        [Test]
        public void WindowsTypeSupportPrepareThrowsWhenTheRequiredBackendIsMissing()
        {
            RequireWindows();
            WithRmwImplementation("rmw_zenoh_cpp", () =>
            {
                UnsatisfiedLinkError exception = Assert.Throws<UnsatisfiedLinkError>(
                    () => TypeSupportBackends.Prepare("ros2cs_w2_missing_fixture"));
                StringAssert.Contains("ros2cs_w2_missing_fixture__rosidl_typesupport_fastrtps_c.dll", exception.Message);
                Assert.Throws<UnsatisfiedLinkError>(() => TypeSupportBackends.Prepare("ros2cs_w2_missing_fixture"));
            });
        }

        [Test]
        public void WindowsLoaderLogCallbacksRunOutsideTheLoaderAndBackendLocks()
        {
            RequireWindows();
            const string package = "ros2cs_w2_reentry_fixture";
            GlobalVariables.RegisterNativeLibraryDirectory(PrepareRenamedFixture(
                Path.Combine(LongPathNativeFixture.ShortDirectory, "reentry"),
                package + "__rosidl_typesupport_fastrtps_c.dll"));
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            int callbacks = 0;
            bool otherThreadFinished = false;
            Ros2csLogger.SetCallback(LogLevel.DEBUG, message =>
            {
                if (!((string)message).Contains("Loading library: ") || Interlocked.Increment(ref callbacks) != 1)
                {
                    return;
                }
                // Another thread takes the backend lock and the loader lock; it must not wait for this callback.
                Task other = Task.Run(() =>
                {
                    _ = TypeSupportBackends.RmwImplementation;
                    loader.FreeLibrary(loader.LoadLibraryNoSuffix("kernel32"));
                });
                otherThreadFinished = other.Wait(TimeSpan.FromSeconds(10));
            });

            WithRmwImplementation("rmw_fastrtps_cpp", () => TypeSupportBackends.Prepare(package));

            Assert.That(callbacks, Is.GreaterThanOrEqualTo(1));
            Assert.That(otherThreadFinished, Is.True, "a loader log callback ran while a loader lock was held");
        }
    }
}
