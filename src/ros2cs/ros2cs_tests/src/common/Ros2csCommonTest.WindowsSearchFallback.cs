// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Modifications by Jianbin Liu:
// - Split Windows search-directory and bare-name fallback tests from Ros2csCommonTest.cs.

using System;
using System.IO;
using System.Runtime.InteropServices;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class Ros2csCommonTest
    {
        [Test]
        public void WindowsSearchCandidateKeepsThePlainPathBelowMaxPath()
        {
            Assert.That(
                DllLoadUtilsWindowsDesktop.ToSearchCandidatePath(@"\\?\C:\ros\bin\rcl.dll"),
                Is.EqualTo(@"C:\ros\bin\rcl.dll"));
            string longPath = @"\\?\C:\" + new string('d', 260) + @"\rcl.dll";
            Assert.That(DllLoadUtilsWindowsDesktop.ToSearchCandidatePath(longPath), Is.EqualTo(longPath));
        }

        [Test]
        public void WindowsBareNameFallbackReusesASystemModuleLoadedUnderItsPlainPath()
        {
            RequireWindows();
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            IntPtr handle = loader.LoadLibraryNoSuffix("kernel32");
            try
            {
                Assert.That(handle, Is.EqualTo(TestNativeMethods.GetModuleHandleW("kernel32.dll")));
            }
            finally
            {
                loader.FreeLibrary(handle);
            }
        }

        [Test]
        public void WindowsBareNameLoadReturnsTheModuleLoadedFromARegisteredDirectory()
        {
            RequireWindows();
            string directory = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.Directory, "bare-name"), "ros2cs_bare_name_fixture.dll");

            GlobalVariables.RegisterNativeLibraryDirectory(directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            IntPtr exact = loader.LoadLibraryNoSuffix("ros2cs_bare_name_fixture");
            IntPtr byName = TestNativeMethods.LoadLibraryW("ros2cs_bare_name_fixture.dll");
            try
            {
                Assert.That(byName, Is.EqualTo(exact));
            }
            finally
            {
                TestNativeMethods.FreeLibrary(byName);
                loader.FreeLibrary(exact);
            }
        }

        [Test]
        public void WindowsSearchDirectoriesKeepOnlyFullyQualifiedPathEntries()
        {
            RequireWindows();
            string[] directories = DllLoadUtilsWindowsDesktop.GetSearchDirectories(
                @"C:\app",
                @"C:\Windows\System32",
                @"C:\ros\bin;;.;bin;\rooted;C:relative; ""C:\quoted dir"" ;\\server\share\bin;C:/forward/bin");

            CollectionAssert.AreEqual(
                new[] { @"C:\app", @"C:\Windows\System32", @"C:\ros\bin", @"C:\quoted dir", @"\\server\share\bin", @"C:\forward\bin" },
                directories);
        }

        [Test]
        public void WindowsSearchDirectoriesToleratesAMissingPathVariable()
        {
            RequireWindows();
            CollectionAssert.AreEqual(
                new[] { @"C:\app", @"C:\Windows\System32" },
                DllLoadUtilsWindowsDesktop.GetSearchDirectories(@"C:\app", @"C:\Windows\System32", null));
        }

        [Test]
        public void WindowsBareNameFallbackLoadsFromALongPathDirectoryWithItsDependency()
        {
            RequireWindows();
            string directory = PrepareDependencyFixture(Path.Combine(LongPathNativeFixture.Directory, "path-search"), true);
            Assert.That(directory.Length, Is.GreaterThan(260));
            string previousPath = Environment.GetEnvironmentVariable("PATH");
            Environment.SetEnvironmentVariable("PATH", directory + ";" + previousPath);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            try
            {
                IntPtr handle = loader.LoadLibraryNoSuffix(LongPathNativeFixture.DependentStem);
                try
                {
                    AssertModulePath(handle, Path.Combine(directory, LongPathNativeFixture.DependentFileName));
                    var value = Marshal.GetDelegateForFunctionPointer<FixtureValue>(
                        loader.GetProcAddress(handle, "ros2cs_long_path_native_dependent_value"));
                    Assert.That(value(), Is.EqualTo(42));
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

        // R2FU overlay builds prepend the plugin directory to PATH and rely on it to provide imports of ROS libraries.
        [Test]
        public void WindowsBareNameFallbackResolvesImportsInPathOrder()
        {
            RequireWindows();
            Assume.That(TestNativeMethods.GetModuleHandleW(LongPathNativeFixture.DependencyFileName), Is.EqualTo(IntPtr.Zero));
            string library = PrepareDependencyFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "import-order-library"), true);
            string dependency = Path.Combine(LongPathNativeFixture.ShortDirectory, "import-order-dependency");
            Directory.CreateDirectory(dependency);
            File.Copy(
                Path.Combine(LongPathNativeFixture.SourceDirectory, LongPathNativeFixture.DependencyFileName),
                Path.Combine(dependency, LongPathNativeFixture.DependencyFileName),
                true);
            string previousPath = Environment.GetEnvironmentVariable("PATH");
            Environment.SetEnvironmentVariable("PATH", dependency + ";" + library + ";" + previousPath);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            try
            {
                IntPtr handle = loader.LoadLibraryNoSuffix(LongPathNativeFixture.DependentStem);
                try
                {
                    AssertModulePath(handle, Path.Combine(library, LongPathNativeFixture.DependentFileName));
                    AssertModulePath(
                        TestNativeMethods.GetModuleHandleW(LongPathNativeFixture.DependencyFileName),
                        Path.Combine(dependency, LongPathNativeFixture.DependencyFileName));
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
        public void WindowsBareNameFallbackReportsSkippedSearchCandidates()
        {
            RequireWindows();
            const string stem = "ros2cs_missing_search_fixture";
            string unusable = Path.Combine(LongPathNativeFixture.ShortDirectory, "search-candidate-directory");
            Directory.CreateDirectory(Path.Combine(unusable, stem + ".dll"));
            string previousPath = Environment.GetEnvironmentVariable("PATH");
            Environment.SetEnvironmentVariable("PATH", unusable + ";" + previousPath);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            try
            {
                var error = Assert.Throws<UnsatisfiedLinkError>(() => loader.LoadLibraryNoSuffix(stem));
                Assert.That(error, Is.Not.InstanceOf<NativeLibraryLoadError>());
                Assert.That(error.Message, Does.Contain("skipped candidates: " + Path.Combine(unusable, stem + ".dll") + " (the candidate is a directory)"));
            }
            finally
            {
                Environment.SetEnvironmentVariable("PATH", previousPath);
            }
        }

        [Test]
        public void WindowsBareNameFallbackLoadsAnExactCandidateFromPath()
        {
            RequireWindows();
            const string stem = "ros2cs_path_search_fixture";
            string directory = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "path-search"), stem + ".dll");
            string previousPath = Environment.GetEnvironmentVariable("PATH");
            Environment.SetEnvironmentVariable("PATH", "relative-entry;" + directory + ";" + previousPath);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            try
            {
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
            finally
            {
                Environment.SetEnvironmentVariable("PATH", previousPath);
            }
        }

        [Test]
        public void WindowsBareNameFallbackNeverLoadsFromTheCurrentDirectory()
        {
            RequireWindows();
            const string fileName = "ros2cs_current_directory_fixture.dll";
            string directory = PrepareRenamedFixture(Path.Combine(LongPathNativeFixture.ShortDirectory, "current-directory"), fileName);
            Assert.That(TestNativeMethods.GetModuleHandleW(fileName), Is.EqualTo(IntPtr.Zero));
            string previousDirectory = Environment.CurrentDirectory;
            Environment.CurrentDirectory = directory;
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
            try
            {
                var error = Assert.Throws<UnsatisfiedLinkError>(
                    () => loader.LoadLibraryNoSuffix("ros2cs_current_directory_fixture"));
                Assert.That(error, Is.Not.InstanceOf<NativeLibraryLoadError>());
                Assert.That(TestNativeMethods.GetModuleHandleW(fileName), Is.EqualTo(IntPtr.Zero));

                // The plain Windows search order would have accepted the planted copy.
                IntPtr planted = TestNativeMethods.LoadLibraryW(fileName);
                Assert.That(planted, Is.Not.EqualTo(IntPtr.Zero));
                TestNativeMethods.FreeLibrary(planted);
            }
            finally
            {
                Environment.CurrentDirectory = previousDirectory;
            }
        }
    }
}
