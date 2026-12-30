// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Modifications by Jianbin Liu:
// - Split Windows exact-load, path identity and registered-directory loader tests from Ros2csCommonTest.cs.

using System;
using System.Collections.Concurrent;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class Ros2csCommonTest
    {
        [Test]
        public void WindowsRegisteredDirectoryUsesAnExtendedLengthCandidatePath()
        {
            RequireWindows();

            string directory = @"C:\long\workspace\Packages\typesupport\Runtime\Ros2ForUnity\Plugins\Windows\x86_64";
            string library = "terun_interfaces_v1_envelope__rosidl_typesupport_c_native.dll";

            string candidate = DllLoadUtilsWindowsDesktop.BuildRegisteredLibraryPath(directory, library);

            Assert.That(candidate, Is.EqualTo(@"\\?\C:\long\workspace\Packages\typesupport\Runtime\Ros2ForUnity\Plugins\Windows\x86_64\" + library));
        }

        [Test]
        public void WindowsRegisteredUncDirectoryUsesAnExtendedLengthCandidatePath()
        {
            RequireWindows();

            string directory = @"\\server\share\Ros2ForUnity\Plugins\Windows\x86_64";
            const string library = "custom_typesupport.dll";

            string candidate = DllLoadUtilsWindowsDesktop.BuildRegisteredLibraryPath(directory, library);

            Assert.That(candidate, Is.EqualTo(@"\\?\UNC\server\share\Ros2ForUnity\Plugins\Windows\x86_64\custom_typesupport.dll"));
        }

        [Test]
        public void WindowsRegisteredDirectoryPreservesAnAlreadyExtendedLengthCandidatePath()
        {
            RequireWindows();

            string directory = @"\\?\C:\long\workspace\Plugins\Windows\x86_64";
            const string library = "custom_typesupport.dll";

            string candidate = DllLoadUtilsWindowsDesktop.BuildRegisteredLibraryPath(directory, library);

            Assert.That(candidate, Is.EqualTo(@"\\?\C:\long\workspace\Plugins\Windows\x86_64\custom_typesupport.dll"));
        }

        [Test]
        public void WindowsDesktopLoaderLoadsTheRegisteredLongPathFixture()
        {
            RequireWindows();

            string fixturePath = PrepareLongPathFixture();
            Assert.That(fixturePath.Length, Is.GreaterThan(260));
            Assert.That(File.Exists(fixturePath), Is.True);

            GlobalVariables.RegisterNativeLibraryDirectory(LongPathNativeFixture.Directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            IntPtr handle = IntPtr.Zero;
            try
            {
                handle = loader.LoadLibraryNoSuffix(LongPathNativeFixture.LibraryStem);
                Assert.That(handle, Is.Not.EqualTo(IntPtr.Zero));
            }
            finally
            {
                loader.FreeLibrary(handle);
            }
        }

        [Test]
        public void WindowsDesktopLoaderDoesNotFallbackAfterExistingRegisteredCandidateFails()
        {
            RequireWindows();

            const string libraryStem = "ros2cs_invalid_registered_native_fixture";
            PrepareLongPathFixture();
            string candidate = DllLoadUtilsWindowsDesktop.BuildRegisteredLibraryPath(
                LongPathNativeFixture.Directory,
                libraryStem + ".dll");
            File.WriteAllText(candidate, "not a native library");

            GlobalVariables.RegisterNativeLibraryDirectory(LongPathNativeFixture.Directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();

            NativeLibraryLoadError exception = Assert.Throws<NativeLibraryLoadError>(
                () => loader.LoadLibraryNoSuffix(libraryStem));

            StringAssert.Contains(candidate, exception.Message);
            Assert.That(exception.CandidatePath, Is.EqualTo(candidate));
            Assert.That(exception.Stage, Is.EqualTo(NativeLibraryLoadStage.Load));
            Assert.That(exception.Win32Error, Is.EqualTo(193));
        }

        [Test]
        public void WindowsExactLoadResolvesSameDirectoryDependencyAtShortPath()
        {
            RequireWindows();
            string directory = PrepareDependencyFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "dependency"), true);

            AssertDependentLoadsFromRegisteredDirectory(directory);
        }

        [Test]
        public void WindowsExactLoadResolvesSameDirectoryDependencyAtLongPath()
        {
            RequireWindows();
            string directory = PrepareDependencyFixture(Path.Combine(LongPathNativeFixture.Directory, "dependency"), true);
            Assert.That(Path.Combine(directory, LongPathNativeFixture.DependentFileName).Length, Is.GreaterThan(300));

            AssertDependentLoadsFromRegisteredDirectory(directory);
        }

        [Test]
        public void WindowsAbsolutePathCandidateResolvesSameDirectoryDependencyAtLongPath()
        {
            RequireWindows();
            string directory = PrepareDependencyFixture(Path.Combine(LongPathNativeFixture.Directory, "absolute"), true);

            GlobalVariables.SetLoaderSettings(false, "", directory + Path.DirectorySeparatorChar);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            IntPtr handle = loader.LoadLibraryNoSuffix(LongPathNativeFixture.DependentStem);
            try
            {
                AssertModulePath(handle, Path.Combine(directory, LongPathNativeFixture.DependentFileName));
            }
            finally
            {
                loader.FreeLibrary(handle);
            }
        }

        [Test]
        public void WindowsAbsolutePathWithoutTrailingSeparatorLoadsCandidate()
        {
            RequireWindows();
            const string stem = "ros2cs_abs_no_slash_fixture";
            string directory = PrepareRenamedFixture(
                Path.Combine(LongPathNativeFixture.ShortDirectory, "abs-no-slash"),
                stem + ".dll");

            GlobalVariables.SetLoaderSettings(
                false,
                "",
                directory.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar));
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            IntPtr handle = loader.LoadLibraryNoSuffix(stem);
            try
            {
                AssertModulePath(handle, Path.Combine(directory, stem + ".dll"));
            }
            finally
            {
                loader.FreeLibrary(handle);
            }
        }

        [Test]
        public void WindowsRegisteredDirectoryTakesPrecedenceOverPath()
        {
            RequireWindows();
            const string stem = "ros2cs_registered_precedence_fixture";
            const string fileName = stem + ".dll";
            Assume.That(TestNativeMethods.GetModuleHandleW(fileName), Is.EqualTo(IntPtr.Zero));
            string pathDirectory = PrepareRenamedFixture(
                Path.Combine(LongPathNativeFixture.ShortDirectory, "precedence-path"),
                fileName);
            string registeredDirectory = PrepareRenamedFixture(
                Path.Combine(LongPathNativeFixture.ShortDirectory, "precedence-registered"),
                fileName);
            string previousPath = Environment.GetEnvironmentVariable("PATH");
            Environment.SetEnvironmentVariable("PATH", pathDirectory + ";" + previousPath);
            GlobalVariables.RegisterNativeLibraryDirectory(registeredDirectory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            try
            {
                IntPtr handle = loader.LoadLibraryNoSuffix(stem);
                try
                {
                    AssertModulePath(handle, Path.Combine(registeredDirectory, fileName));
                }
                finally
                {
                    loader.FreeLibrary(handle);
                }
            }
            finally
            {
                Environment.SetEnvironmentVariable("PATH", previousPath);
            }
        }

        [Test]
        public void WindowsExactLoadRejectsASameNameModuleFromAnotherDirectory()
        {
            RequireWindows();
            const string fileName = "ros2cs_identity_fixture.dll";
            string first = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "identity-a"), fileName);
            string second = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "identity-b"), fileName);

            GlobalVariables.RegisterNativeLibraryDirectory(first);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            IntPtr handle = loader.LoadLibraryNoSuffix("ros2cs_identity_fixture");
            try
            {
                GlobalVariables.SetLoaderSettings(false, "", "");
                GlobalVariables.RegisterNativeLibraryDirectory(second);

                NativeLibraryLoadError exception = Assert.Throws<NativeLibraryLoadError>(
                    () => loader.LoadLibraryNoSuffix("ros2cs_identity_fixture"));

                Assert.That(exception.Stage, Is.EqualTo(NativeLibraryLoadStage.Identity));

                StringAssert.Contains(Path.Combine(first, fileName), exception.Message);
                StringAssert.Contains(Path.Combine(second, fileName), exception.Message);
            }
            finally
            {
                loader.FreeLibrary(handle);
            }
        }

        [Test]
        public void WindowsExactLoadReportsMissingDependencyWithoutFallback()
        {
            RequireWindows();
            string directory = PrepareDependencyFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "missing-dependency"), false);
            string candidate = Path.Combine(directory, LongPathNativeFixture.DependentFileName);
            Assert.That(TestNativeMethods.GetModuleHandleW(LongPathNativeFixture.DependencyFileName), Is.EqualTo(IntPtr.Zero));

            GlobalVariables.RegisterNativeLibraryDirectory(directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();

            NativeLibraryLoadError exception = Assert.Throws<NativeLibraryLoadError>(
                () => loader.LoadLibraryNoSuffix(LongPathNativeFixture.DependentStem));

            StringAssert.Contains(candidate, exception.Message);
            Assert.That(exception.Stage, Is.EqualTo(NativeLibraryLoadStage.Load));
            Assert.That(exception.Win32Error, Is.EqualTo(126));
        }

        [Test]
        public void WindowsConcurrentExactLoadsOfOneFileReturnOneModule()
        {
            RequireWindows();
            string directory = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.Directory, "concurrent-same"), "ros2cs_concurrent_fixture.dll");
            GlobalVariables.RegisterNativeLibraryDirectory(directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            var handles = new ConcurrentBag<IntPtr>();

            using (var barrier = new Barrier(8))
            {
                Task[] tasks = new Task[8];
                for (int i = 0; i < tasks.Length; i++)
                {
                    tasks[i] = Task.Run(() =>
                    {
                        barrier.SignalAndWait();
                        handles.Add(loader.LoadLibraryNoSuffix("ros2cs_concurrent_fixture"));
                    });
                }
                Task.WaitAll(tasks);
            }

            try
            {
                Assert.That(handles, Has.Count.EqualTo(8));
                Assert.That(handles.Distinct().Count(), Is.EqualTo(1));
            }
            finally
            {
                foreach (IntPtr handle in handles)
                {
                    loader.FreeLibrary(handle);
                }
            }
        }

        [Test]
        public void WindowsProbeTreatsOnlyFileAndPathNotFoundAsMissing()
        {
            Assert.That(DllLoadUtilsWindowsDesktop.IsMissingCandidateError(2), Is.True);
            Assert.That(DllLoadUtilsWindowsDesktop.IsMissingCandidateError(3), Is.True);
            Assert.That(DllLoadUtilsWindowsDesktop.IsMissingCandidateError(5), Is.False);
            Assert.That(DllLoadUtilsWindowsDesktop.IsMissingCandidateError(123), Is.False);
            Assert.That(DllLoadUtilsWindowsDesktop.IsMissingCandidateError(206), Is.False);
        }

        [Test]
        public void WindowsModulePathComparisonIgnoresExtendedPrefixSeparatorsAndCase()
        {
            Assert.That(DllLoadUtilsWindowsDesktop.IsSameModulePath(@"\\?\C:\A\b.dll", @"c:/a/B.DLL"), Is.True);
            Assert.That(DllLoadUtilsWindowsDesktop.IsSameModulePath(@"\\?\UNC\server\share\b.dll", @"\\server\share\b.dll"), Is.True);
            Assert.That(DllLoadUtilsWindowsDesktop.IsSameModulePath(@"C:\A\b.dll", @"C:\B\b.dll"), Is.False);
        }

        [Test]
        public void WindowsExactLoadRejectsARegisteredCandidateThatIsADirectory()
        {
            RequireWindows();
            string directory = Path.Combine(LongPathNativeFixture.ShortDirectory, "directory-candidate");
            Directory.CreateDirectory(Path.Combine(directory, "ros2cs_directory_candidate.dll"));

            GlobalVariables.RegisterNativeLibraryDirectory(directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();

            NativeLibraryLoadError exception = Assert.Throws<NativeLibraryLoadError>(
                () => loader.LoadLibraryNoSuffix("ros2cs_directory_candidate"));

            Assert.That(exception.Stage, Is.EqualTo(NativeLibraryLoadStage.Probe));
        }

        [Test]
        public void WindowsExactLoadKeepsModuleReferenceCountsPaired()
        {
            RequireWindows();
            const string fileName = "ros2cs_refcount_fixture.dll";
            GlobalVariables.RegisterNativeLibraryDirectory(
                PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "refcount"), fileName));
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();

            IntPtr first = loader.LoadLibraryNoSuffix("ros2cs_refcount_fixture");
            IntPtr second = loader.LoadLibraryNoSuffix("ros2cs_refcount_fixture");
            Assert.That(second, Is.EqualTo(first));
            loader.FreeLibrary(first);
            loader.FreeLibrary(second);

            Assert.That(TestNativeMethods.GetModuleHandleW(fileName), Is.EqualTo(IntPtr.Zero),
                "the identity check must release the module reference it takes");
        }
    }
}
