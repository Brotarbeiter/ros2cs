// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Modifications by Jianbin Liu:
// - Added isolated coverage for ros2cs_common primitives.
// - Added Windows native-loader registration and extended-length path coverage.
// - Added NativeLibraryHandle explicit-dispose and finalizer ownership regressions.
// - Added direct-spin fallback log-severity coverage.
// - Added Windows exact-load coverage for same-directory dependencies, module identity and bare-name reuse.
// - Added typesupport backend preload coverage for the RMW map, registered long directories and missing backends.
// - Added loader log-callback lock and module reference-count regressions.
// - Added Linux coverage that the bare-name fallback runs only for absent configured files.
// - Added Windows coverage that the bare-name fallback searches PATH exactly and never the current directory.
// - Split Ros2csCommonTest into partial files under src/common/.

using System;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using NUnit.Framework;

namespace ROS2.Test
{
    [TestFixture]
    public partial class Ros2csCommonTest
    {
        private static readonly TimeSpan EndpointDiscoveryTimeout = TimeSpan.FromSeconds(5);

        [SetUp]
        public void ResetCommonState()
        {
            Ros2csLogger.LogLevel = LogLevel.DEBUG;
            GlobalVariables.SetLoaderSettings(false, "", "");
        }

        [TearDown]
        public void ClearLoggerCallbacks()
        {
            foreach (LogLevel level in Enum.GetValues(typeof(LogLevel)))
            {
                Ros2csLogger.SetCallback(level, null);
            }
            Ros2csLogger.SetCallbackExceptionHandler(null);
            GlobalVariables.SetLoaderSettings(false, "", "");
        }

        /// <summary>Creates an unreleased handle without leaving a JIT-visible strong reference.</summary>
        [MethodImpl(MethodImplOptions.NoInlining)]
        private static WeakReference CreateUnreleasedNativeLibraryHandle(RecordingDllLoadUtils loader)
        {
            return new WeakReference(NativeLibraryHandle.FromHandle(loader, new IntPtr(1)));
        }

        /// <summary>Fake loader that records only the unload calls relevant to ownership tests.</summary>
        private sealed class RecordingDllLoadUtils : DllLoadUtils
        {
            public int FreeLibraryCalls { get; private set; }

            public IntPtr LoadLibrary(string fileName) => new IntPtr(1);

            public IntPtr LoadLibraryNoSuffix(string fileName) => new IntPtr(1);

            public void FreeLibrary(IntPtr handle)
            {
                FreeLibraryCalls++;
            }

            public IntPtr GetProcAddress(IntPtr dllHandle, string name) => IntPtr.Zero;
        }

        private static void RequireWindows()
        {
            if (!RuntimeInformation.IsOSPlatform(OSPlatform.Windows))
            {
                Assert.Ignore("Windows-only native loader coverage.");
            }
        }

        private static void RequireLinux()
        {
            if (!RuntimeInformation.IsOSPlatform(OSPlatform.Linux))
            {
                Assert.Ignore("Linux-only native loader coverage.");
            }
        }

        private static string CreateTemporaryDirectory(string prefix)
        {
            string directory = Path.Combine(Path.GetTempPath(), prefix + "_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(directory);
            return directory;
        }

        private static void WithRmwImplementation(string identifier, Action action)
        {
            string previous = TypeSupportBackends.RmwImplementation;
            TypeSupportBackends.RmwImplementation = identifier;
            try
            {
                action();
            }
            finally
            {
                TypeSupportBackends.RmwImplementation = previous;
            }
        }

        private static string GetTestNativeDirectory(string name)
        {
            return Path.GetFullPath(Path.Combine(Path.GetTempPath(), "ros2cs-native-directory-tests", name));
        }

        private static string PrepareDependencyFixture(string directory, bool includeDependency)
        {
            Directory.CreateDirectory(directory);
            File.Copy(
                Path.Combine(LongPathNativeFixture.SourceDirectory, LongPathNativeFixture.DependentFileName),
                Path.Combine(directory, LongPathNativeFixture.DependentFileName),
                true);
            string dependency = Path.Combine(directory, LongPathNativeFixture.DependencyFileName);
            if (includeDependency)
            {
                File.Copy(Path.Combine(LongPathNativeFixture.SourceDirectory, LongPathNativeFixture.DependencyFileName), dependency, true);
            }
            else if (File.Exists(dependency))
            {
                File.Delete(dependency);
            }
            return directory;
        }

        private static string PrepareRenamedFixture(string directory, string fileName)
        {
            Directory.CreateDirectory(directory);
            File.Copy(
                Path.Combine(LongPathNativeFixture.SourceDirectory, LongPathNativeFixture.LibraryFileName),
                Path.Combine(directory, fileName),
                true);
            return directory;
        }

        private static void AssertDependentLoadsFromRegisteredDirectory(string directory)
        {
            GlobalVariables.RegisterNativeLibraryDirectory(directory);
            var loader = (DllLoadUtils)new DllLoadUtilsWindowsDesktop();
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

        private static void AssertModulePath(IntPtr handle, string expectedPath)
        {
            var buffer = new char[32768];
            uint length = TestNativeMethods.GetModuleFileNameW(handle, buffer, (uint)buffer.Length);
            Assert.That(length, Is.GreaterThan(0u));
            string actual = new string(buffer, 0, (int)length);
            if (actual.StartsWith(@"\\?\", StringComparison.Ordinal))
            {
                actual = actual.Substring(4);
            }
            Assert.That(actual, Is.EqualTo(expectedPath).IgnoreCase);
        }

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate int FixtureValue();

        private static class TestNativeMethods
        {
            [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
            internal static extern IntPtr LoadLibraryW(string fileName);

            [DllImport("kernel32.dll", SetLastError = true, ExactSpelling = true)]
            internal static extern bool FreeLibrary(IntPtr handle);

            [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
            internal static extern IntPtr GetModuleHandleW(string moduleName);

            [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
            internal static extern uint GetModuleFileNameW(IntPtr module, [Out] char[] fileName, uint size);
        }

        private static string PrepareLongPathFixture()
        {
            string sourcePath = Path.Combine(
                LongPathNativeFixture.SourceDirectory,
                LongPathNativeFixture.LibraryFileName);
            Assert.That(File.Exists(sourcePath), Is.True);

            // MSVC cannot link directly to a >MAX_PATH output path, so only the test fixture
            // is copied into the isolated build tree. Product packaging never uses this path.
            Directory.CreateDirectory(LongPathNativeFixture.ExtendedDirectory);
            string fixturePath = Path.Combine(
                LongPathNativeFixture.ExtendedDirectory,
                LongPathNativeFixture.LibraryFileName);
            File.Copy(sourcePath, fixturePath, true);
            return fixturePath;
        }
    }
}
