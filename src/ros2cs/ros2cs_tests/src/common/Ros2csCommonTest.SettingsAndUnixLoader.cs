// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Modifications by Jianbin Liu:
// - Split loader settings, directory registration and Unix loader tests from Ros2csCommonTest.cs.

using System;
using System.Collections.Concurrent;
using System.IO;
using System.Threading.Tasks;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class Ros2csCommonTest
    {
        [Test]
        public void LoaderSettingsCanBeReplacedAtomically()
        {
            GlobalVariables.SetLoaderSettings(true, "libdependency.dylib", "/tmp/ros2cs/");

            Assert.That(GlobalVariables.preloadLibrary, Is.True);
            Assert.That(GlobalVariables.preloadLibraryName, Is.EqualTo("libdependency.dylib"));
            Assert.That(GlobalVariables.absolutePath, Is.EqualTo("/tmp/ros2cs/"));
        }

        [Test]
        public void LoaderSettingsNormalizeNullStrings()
        {
            GlobalVariables.SetLoaderSettings(true, null, null);

            Assert.That(GlobalVariables.preloadLibrary, Is.True);
            Assert.That(GlobalVariables.preloadLibraryName, Is.EqualTo(""));
            Assert.That(GlobalVariables.absolutePath, Is.EqualTo(""));
        }

        [Test]
        public void RegisteredNativeDirectoriesAreDeduplicatedAndResetWithLoaderSettings()
        {
            string customDirectory = GetTestNativeDirectory("custom-plugins");
            string otherDirectory = GetTestNativeDirectory("other-plugins");
            GlobalVariables.RegisterNativeLibraryDirectory(customDirectory);
            GlobalVariables.RegisterNativeLibraryDirectory(customDirectory);
            GlobalVariables.RegisterNativeLibraryDirectory(otherDirectory);

            CollectionAssert.AreEqual(
                new[] { customDirectory, otherDirectory },
                GlobalVariables.GetRegisteredNativeLibraryDirectories());

            GlobalVariables.SetLoaderSettings(false, "", "");

            CollectionAssert.IsEmpty(GlobalVariables.GetRegisteredNativeLibraryDirectories());
        }

        [Test]
        public void RegisteredNativeDirectoriesReturnDefensiveSnapshotCopies()
        {
            string customDirectory = GetTestNativeDirectory("custom-plugins");
            GlobalVariables.RegisterNativeLibraryDirectory(customDirectory);

            string[] firstSnapshot = GlobalVariables.GetRegisteredNativeLibraryDirectories();
            firstSnapshot[0] = GetTestNativeDirectory("tampered");

            CollectionAssert.AreEquivalent(
                new[] { customDirectory },
                GlobalVariables.GetRegisteredNativeLibraryDirectories());
        }

        [Test]
        public void RegisteredNativeDirectoriesRemainDeduplicatedDuringConcurrentRegistration()
        {
            string customDirectory = GetTestNativeDirectory("custom-plugins");
            string otherDirectory = GetTestNativeDirectory("other-plugins");
            var failures = new ConcurrentQueue<Exception>();

            Parallel.For(0, 128, index =>
            {
                try
                {
                    GlobalVariables.RegisterNativeLibraryDirectory(
                        index % 2 == 0
                            ? customDirectory
                            : otherDirectory);
                    string[] snapshot = GlobalVariables.GetRegisteredNativeLibraryDirectories();
                    if (snapshot.Length > 2)
                    {
                        throw new InvalidOperationException("Registered directory snapshot contains duplicates.");
                    }
                }
                catch (Exception exception)
                {
                    failures.Enqueue(exception);
                }
            });

            Assert.That(failures, Is.Empty);
            CollectionAssert.AreEquivalent(
                new[] { customDirectory, otherDirectory },
                GlobalVariables.GetRegisteredNativeLibraryDirectories());
        }

        [Test]
        public void UnixConfiguredLibraryThatFailsToLoadIsNotReplacedByTheDefaultSearch()
        {
            RequireLinux();
            string directory = CreateTemporaryDirectory("ros2cs_unix_broken_candidate");
            try
            {
                // librcutils.so is reachable through the ROS LD_LIBRARY_PATH; a broken copy in the
                // configured directory must fail with its own error instead of loading that copy.
                File.WriteAllText(Path.Combine(directory, "librcutils.so"), "not an ELF image");
                GlobalVariables.SetLoaderSettings(false, "", directory + Path.DirectorySeparatorChar);
                var loader = (DllLoadUtils)new DllLoadUtilsUnix();

                var error = Assert.Throws<UnsatisfiedLinkError>(() => loader.LoadLibraryNoSuffix("rcutils"));
                Assert.That(error.Message, Does.StartWith(Path.Combine(directory, "librcutils.so")));
            }
            finally
            {
                Directory.Delete(directory, true);
            }
        }

        [Test]
        public void UnixConfiguredLibraryWithoutTrailingSeparatorUsesDirectoryJoin()
        {
            RequireLinux();
            string directory = CreateTemporaryDirectory("ros2cs_unix_no_slash");
            try
            {
                File.WriteAllText(Path.Combine(directory, "librcutils.so"), "not an ELF image");
                GlobalVariables.SetLoaderSettings(false, "", directory.TrimEnd(Path.DirectorySeparatorChar));
                var loader = (DllLoadUtils)new DllLoadUtilsUnix();

                var error = Assert.Throws<UnsatisfiedLinkError>(() => loader.LoadLibraryNoSuffix("rcutils"));
                Assert.That(error.Message, Does.StartWith(Path.Combine(directory, "librcutils.so")));
            }
            finally
            {
                Directory.Delete(directory, true);
            }
        }

        [Test]
        public void UnixMissingConfiguredLibraryFallsBackToTheDefaultSearch()
        {
            RequireLinux();
            string directory = CreateTemporaryDirectory("ros2cs_unix_missing_candidate");
            try
            {
                GlobalVariables.SetLoaderSettings(false, "", directory + Path.DirectorySeparatorChar);
                var loader = (DllLoadUtils)new DllLoadUtilsUnix();

                IntPtr handle = loader.LoadLibraryNoSuffix("rcutils");
                Assert.That(handle, Is.Not.EqualTo(IntPtr.Zero));
                loader.FreeLibrary(handle);
            }
            finally
            {
                Directory.Delete(directory, true);
            }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void UnixInvalidConfiguredPathKeepsItsLoadError(bool danglingLink)
        {
            RequireLinux();
            string directory = CreateTemporaryDirectory("ros2cs_unix_invalid_candidate");
            try
            {
                string candidate = Path.Combine(directory, "librcutils.so");
                if (danglingLink)
                {
                    File.CreateSymbolicLink(candidate, Path.Combine(directory, "missing-target.so"));
                }
                else
                {
                    string nonDirectory = Path.Combine(directory, "not-a-directory");
                    File.WriteAllText(nonDirectory, "");
                    candidate = Path.Combine(nonDirectory, "librcutils.so");
                }
                GlobalVariables.SetLoaderSettings(false, "", Path.GetDirectoryName(candidate) + Path.DirectorySeparatorChar);
                var loader = (DllLoadUtils)new DllLoadUtilsUnix();

                var error = Assert.Throws<UnsatisfiedLinkError>(() =>
                {
                    IntPtr handle = loader.LoadLibraryNoSuffix("rcutils");
                    loader.FreeLibrary(handle);
                });
                Assert.That(error.Message, Does.StartWith(candidate));
            }
            finally
            {
                Directory.Delete(directory, true);
            }
        }
    }
}
