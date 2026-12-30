// Copyright 2019-2021 Robotec.ai
// Copyright 2016-2018 Esteve Fernandez <esteve@apache.org>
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
// - Added disposable ownership for native library handles.
// - Hardened platform detection and native unload guards.
// - Prevented NativeLibraryHandle finalizers from invoking native loader APIs during host shutdown.
// - Split platform loader implementations into dedicated files under loader/.

// Based on http://dimitry-i.blogspot.com.es/2013/01/mononet-how-to-dynamically-load-native.html

using System;
using System.Runtime.InteropServices;

namespace ROS2
{
  /// <summary>Native loader platform selected by <see cref="DllLoadUtilsFactory"/>.</summary>
  public enum Platform
  {
    /// <summary>Linux/Unix loader using <c>libdl.so.2</c> and <c>.so</c> libraries.</summary>
    Unix,
    /// <summary>macOS loader using <c>libdl.dylib</c> and <c>.dylib</c> libraries.</summary>
    MacOSX,
    /// <summary>Windows desktop loader using kernel32 library loading APIs.</summary>
    WindowsDesktop,
    /// <summary>Universal Windows Platform loader using packaged-library APIs.</summary>
    UWP,
    /// <summary>Unsupported or unrecognized runtime platform.</summary>
    Unknown
  }

  public class DllLoadUtilsFactory
  {
    [DllImport("api-ms-win-core-libraryloader-l2-1-0.dll", EntryPoint = "LoadPackagedLibrary", SetLastError = true, ExactSpelling = true)]
    private static extern IntPtr LoadPackagedLibrary([MarshalAs(UnmanagedType.LPWStr)] string fileName, int reserved = 0);

    [DllImport("api-ms-win-core-libraryloader-l1-2-0.dll", EntryPoint = "FreeLibrary", SetLastError = true, ExactSpelling = true)]
    private static extern int FreeLibraryUWP(IntPtr handle);

    public static DllLoadUtils GetDllLoadUtils()
    {
      switch (CheckPlatform())
      {
        case Platform.Unix:
          return new DllLoadUtilsUnix();
        case Platform.MacOSX:
          return new DllLoadUtilsMacOSX();
        case Platform.WindowsDesktop:
          return new DllLoadUtilsWindowsDesktop();
        case Platform.UWP:
          return new DllLoadUtilsUWP();
        case Platform.Unknown:
        default:
          throw new UnknownPlatformError();
      }
    }

    private static bool IsUWP()
    {
      try
      {
        // Probe a stable system library; app containers reject this path on desktop-only runtimes.
        IntPtr ptr = LoadPackagedLibrary("kernel32.dll");
        if (ptr == IntPtr.Zero)
        {
          return false;
        }
        FreeLibraryUWP(ptr);
        return true;
      }
      catch (Exception e) when (
          e is TypeLoadException ||
          e is DllNotFoundException ||
          e is EntryPointNotFoundException ||
          e is BadImageFormatException)
      {
        return false;
      }
    }

    private static Platform CheckPlatform()
    {
      // Prefer RuntimeInformation for coarse OS detection before probing platform-specific loaders.
      if (RuntimeInformation.IsOSPlatform(OSPlatform.Windows))
      {
        return IsUWP() ? Platform.UWP : Platform.WindowsDesktop;
      }
      if (RuntimeInformation.IsOSPlatform(OSPlatform.OSX))
      {
        return Platform.MacOSX;
      }
      if (RuntimeInformation.IsOSPlatform(OSPlatform.Linux))
      {
        return Platform.Unix;
      }
      return Platform.Unknown;
    }
  }

  /// <summary>Platform-agnostic native library loader contract used by ros2cs.</summary>
  public interface DllLoadUtils
  {
    /// <summary>
    /// Load a ros2cs-style generated native library by appending the platform-specific
    /// <c>_native</c> infix and native library extension.
    /// </summary>
    IntPtr LoadLibrary(string fileName);

    /// <summary>
    /// Load a native library by appending only the platform-specific native library extension.
    /// </summary>
    IntPtr LoadLibraryNoSuffix(string fileName);

    /// <summary>Release a native library handle returned by this loader.</summary>
    void FreeLibrary(IntPtr handle);

    /// <summary>Resolve a native symbol from a loaded library handle.</summary>
    IntPtr GetProcAddress(IntPtr dllHandle, string name);
  }

  /// <summary>Owns a loaded native library and releases it when disposed.</summary>
  /// <remarks>
  /// Keeps native libraries alive while delegates created from them remain reachable.
  /// Only explicit <see cref="Dispose()"/> invokes the native loader; finalization
  /// clears managed ownership and leaves process-exit cleanup to the operating system.
  /// </remarks>
  public sealed class NativeLibraryHandle : IDisposable
  {
    private readonly DllLoadUtils dllLoadUtils;
    private readonly object mutex = new object();
    private IntPtr handle;
    private bool disposed;

    private NativeLibraryHandle(DllLoadUtils dllLoadUtils, IntPtr handle)
    {
      this.dllLoadUtils = dllLoadUtils;
      this.handle = handle;
    }

    /// <summary>Native library handle used for symbol resolution.</summary>
    public IntPtr Handle
    {
      get
      {
        lock (mutex)
        {
          if (disposed)
          {
            throw new ObjectDisposedException(nameof(NativeLibraryHandle));
          }
          return handle;
        }
      }
    }

    /// <summary>Load a ros2cs-style native library and wrap ownership of the returned handle.</summary>
    public static NativeLibraryHandle LoadLibrary(DllLoadUtils dllLoadUtils, string fileName)
    {
      return new NativeLibraryHandle(dllLoadUtils, dllLoadUtils.LoadLibrary(fileName));
    }

    /// <summary>Load a native library by its exact platform name and wrap ownership of the handle.</summary>
    public static NativeLibraryHandle LoadLibraryNoSuffix(DllLoadUtils dllLoadUtils, string fileName)
    {
      return new NativeLibraryHandle(dllLoadUtils, dllLoadUtils.LoadLibraryNoSuffix(fileName));
    }

    /// <summary>Wrap an already loaded native library handle so it is released exactly once.</summary>
    public static NativeLibraryHandle FromHandle(DllLoadUtils dllLoadUtils, IntPtr handle)
    {
      if (handle == IntPtr.Zero)
      {
        throw new ArgumentException("Native library handle cannot be zero", nameof(handle));
      }
      return new NativeLibraryHandle(dllLoadUtils, handle);
    }

    /// <summary>Clears managed ownership without invoking a native loader API during host teardown.</summary>
    ~NativeLibraryHandle()
    {
      Dispose(false);
    }

    /// <summary>Release the native library handle.</summary>
    public void Dispose()
    {
      Dispose(true);
      GC.SuppressFinalize(this);
    }

    /// <summary>
    /// Releases managed ownership for both paths and unloads natively only for explicit disposal.
    /// </summary>
    private void Dispose(bool disposing)
    {
      lock (mutex)
      {
        if (disposed)
        {
          return;
        }

        try
        {
          // The finalizer can run after a host such as Unity has started
          // unloading its Mono/native runtime. Calling a native loader entry
          // point then is unsafe and can terminate the process. Explicit
          // ownership still releases immediately; process teardown lets the
          // operating system reclaim an undisposed handle.
          if (disposing && handle != IntPtr.Zero)
          {
            dllLoadUtils.FreeLibrary(handle);
          }
        }
        catch
        {
        }
        finally
        {
          handle = IntPtr.Zero;
          disposed = true;
        }
      }
    }
  }
}
