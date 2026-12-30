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
// - Reworked Linux/macOS preload tracking to avoid stale handles.
// - Limited the Unix/macOS bare-name fallback to configured files that do not exist.
// - Combined GlobalVariables.absolutePath with library names via Path.Combine.
// - Split Unix/macOS loaders out of DllLoadUtils.cs for maintainability.

using System;
using System.IO;
using System.Runtime.InteropServices;

namespace ROS2
{
  internal static class UnixLibraryPath
  {
    private const int ENOENT = 2;

    [DllImport("libc.so.6", EntryPoint = "readlink", ExactSpelling = true, SetLastError = true)]
    private static extern IntPtr ReadLinkLinux(string path, out byte buffer, UIntPtr size);

    [DllImport("/usr/lib/libSystem.B.dylib", EntryPoint = "readlink", ExactSpelling = true, SetLastError = true)]
    private static extern IntPtr ReadLinkMacOS(string path, out byte buffer, UIntPtr size);

    /// <summary>Allow fallback only for ENOENT, without following a dangling leaf symlink.</summary>
    internal static bool IsAbsent(string path)
    {
      IntPtr result = RuntimeInformation.IsOSPlatform(OSPlatform.OSX)
        ? ReadLinkMacOS(path, out _, (UIntPtr)1)
        : ReadLinkLinux(path, out _, (UIntPtr)1);
      return result.ToInt64() == -1 && Marshal.GetLastWin32Error() == ENOENT;
    }
  }

  /// <summary>Native library loader for Linux/Unix processes using <c>dlopen</c>.</summary>
  internal class DllLoadUtilsUnix : DllLoadUtils
  {
    [DllImport("libdl.so.2", ExactSpelling = true)]
    private static extern IntPtr dlopen(String fileName, int flags);

    [DllImport("libdl.so.2", ExactSpelling = true)]
    private static extern IntPtr dlsym(IntPtr handle, String symbol);

    [DllImport("libdl.so.2", ExactSpelling = true)]
    private static extern int dlclose(IntPtr handle);

    [DllImport("libdl.so.2", ExactSpelling = true)]
    private static extern IntPtr dlerror();

    // RTLD_NOW (2): resolve all symbols immediately; dlopen fails if any symbol is missing.
    const int RTLD_NOW = 2;

    // Keep one preloaded dependency alive for Unity editor/player native plugin stability.
    // Tracks the exact preload target so path/name changes refresh the native handle.
    private static string preloadedLibraryKey = "";
    // Retains ownership of the preloaded dependency for the lifetime of the Unix loader.
    private static NativeLibraryHandle preloadedLibraryHandle = null;
    private static readonly object preloadMutex = new object();

    /// <summary>Preload a configured dependency once per absolute path/name pair.</summary>
    void CheckPreloadLibraries(GlobalVariables.Snapshot settings)
    {
      string preloadKey = settings.AbsolutePath + "|" + settings.PreloadLibraryName;
      if (settings.PreloadLibraryName == "")
      {
        return;
      }

      lock (preloadMutex)
      {
        if (preloadedLibraryKey == preloadKey)
        {
          return;
        }

        Ros2csLogger.GetInstance().LogDebug(() => "Preloading " + settings.PreloadLibraryName);
        IntPtr libPtr = Load(settings.PreloadLibraryName, settings.AbsolutePath);
        NativeLibraryHandle newHandle = NativeLibraryHandle.FromHandle(this, libPtr);
        NativeLibraryHandle oldHandle = preloadedLibraryHandle;
        preloadedLibraryHandle = newHandle;
        preloadedLibraryKey = preloadKey;

        Ros2csLogger.GetInstance().LogDebug(() => "Preloading " + settings.PreloadLibraryName + " successful.");

        if (oldHandle != null)
        {
          oldHandle.Dispose();
        }
      }
    }

    public void FreeLibrary(IntPtr handle)
    {
      if (handle != IntPtr.Zero)
      {
        dlclose(handle);
      }
    }

    public IntPtr GetProcAddress(IntPtr dllHandle, string name)
    {
      // clear previous errors if any
      dlerror();
      var res = dlsym(dllHandle, name);
      var errPtr = dlerror();
      if (errPtr != IntPtr.Zero)
      {
        throw new EntryPointNotFoundException(name + ": " + Marshal.PtrToStringAnsi(errPtr));
      }
      return res;
    }

    private IntPtr Load(string libraryFileName, string absolutePath)
    {
      string libraryPath = String.IsNullOrEmpty(absolutePath)
        ? libraryFileName
        : Path.Combine(absolutePath, libraryFileName);
      Ros2csLogger.GetInstance().LogDebug(() => "Loading lib: " + libraryPath);
      IntPtr ptr = dlopen(libraryPath, RTLD_NOW);
      if (ptr == IntPtr.Zero)
      {
        string detail = Marshal.PtrToStringAnsi(dlerror());
        if (!String.IsNullOrEmpty(absolutePath) && UnixLibraryPath.IsAbsent(libraryPath))
        {
          Ros2csLogger.GetInstance().LogDebug(() => "Could not find " + libraryPath + ": " + detail + ". Fallback to " + libraryFileName);
          return Load(libraryFileName, "");
        }
        throw new UnsatisfiedLinkError(String.IsNullOrEmpty(detail) ? libraryPath : libraryPath + ": " + detail);
      }
      Ros2csLogger.GetInstance().LogDebug(() => "Loaded library: " + libraryPath);
      return ptr;
    }

    private IntPtr LoadLibraryByName(string libraryFileName)
    {
      GlobalVariables.Snapshot settings = GlobalVariables.GetSnapshot();
      if (settings.PreloadLibrary)
      {
        CheckPreloadLibraries(settings);
      }
      return Load(libraryFileName, settings.AbsolutePath);
    }

    public IntPtr LoadLibrary(string fileName)
    {
      string libraryName = "lib" + fileName + "_native.so";
      return LoadLibraryByName(libraryName);
    }

    public IntPtr LoadLibraryNoSuffix(string fileName)
    {
      string libraryName = "lib" + fileName + ".so";
      return LoadLibraryByName(libraryName);
    }
  }

  /// <summary>Native library loader for macOS processes using <c>dlopen</c>.</summary>
  /// <remarks>
  /// Kept separate from <see cref="DllLoadUtilsUnix"/> because the P/Invoke library name
  /// and native library suffix differ, and keeping each class explicit makes future
  /// platform-specific loader changes localized.
  /// </remarks>
  internal class DllLoadUtilsMacOSX : DllLoadUtils
  {
    [DllImport("libdl.dylib", ExactSpelling = true)]
    private static extern IntPtr dlopen(String fileName, int flags);

    [DllImport("libdl.dylib", ExactSpelling = true)]
    private static extern IntPtr dlsym(IntPtr handle, String symbol);

    [DllImport("libdl.dylib", ExactSpelling = true)]
    private static extern int dlclose(IntPtr handle);

    [DllImport("libdl.dylib", ExactSpelling = true)]
    private static extern IntPtr dlerror();

    // RTLD_NOW (2): resolve all symbols immediately; dlopen fails if any symbol is missing.
    const int RTLD_NOW = 2;
    private static string preloadedLibraryKey = "";
    private static NativeLibraryHandle preloadedLibraryHandle = null;
    private static readonly object preloadMutex = new object();

    /// <summary>Preload a configured dependency once per absolute path/name pair.</summary>
    private void CheckPreloadLibraries(GlobalVariables.Snapshot settings)
    {
      string preloadKey = settings.AbsolutePath + "|" + settings.PreloadLibraryName;
      if (settings.PreloadLibraryName == "")
      {
        return;
      }

      lock (preloadMutex)
      {
        if (preloadedLibraryKey == preloadKey)
        {
          return;
        }

        Ros2csLogger.GetInstance().LogDebug(() => "Preloading " + settings.PreloadLibraryName);
        IntPtr libPtr = Load(settings.PreloadLibraryName, settings.AbsolutePath);
        NativeLibraryHandle newHandle = NativeLibraryHandle.FromHandle(this, libPtr);
        NativeLibraryHandle oldHandle = preloadedLibraryHandle;
        preloadedLibraryHandle = newHandle;
        preloadedLibraryKey = preloadKey;

        Ros2csLogger.GetInstance().LogDebug(() => "Preloading " + settings.PreloadLibraryName + " successful.");

        if (oldHandle != null)
        {
          oldHandle.Dispose();
        }
      }
    }

    public void FreeLibrary(IntPtr handle)
    {
      if (handle != IntPtr.Zero)
      {
        dlclose(handle);
      }
    }

    public IntPtr GetProcAddress(IntPtr dllHandle, string name)
    {
      // clear previous errors if any
      dlerror();
      var res = dlsym(dllHandle, name);
      var errPtr = dlerror();
      if (errPtr != IntPtr.Zero)
      {
        throw new EntryPointNotFoundException(name + ": " + Marshal.PtrToStringAnsi(errPtr));
      }
      return res;
    }

    private IntPtr Load(string libraryFileName, string absolutePath)
    {
      string libraryPath = String.IsNullOrEmpty(absolutePath)
        ? libraryFileName
        : Path.Combine(absolutePath, libraryFileName);
      Ros2csLogger.GetInstance().LogDebug(() => "Loading lib: " + libraryPath);
      IntPtr ptr = dlopen(libraryPath, RTLD_NOW);
      if (ptr == IntPtr.Zero)
      {
        string detail = Marshal.PtrToStringAnsi(dlerror());
        if (!String.IsNullOrEmpty(absolutePath) && UnixLibraryPath.IsAbsent(libraryPath))
        {
          Ros2csLogger.GetInstance().LogDebug(() => "Could not find " + libraryPath + ": " + detail + ". Fallback to " + libraryFileName);
          return Load(libraryFileName, "");
        }
        throw new UnsatisfiedLinkError(String.IsNullOrEmpty(detail) ? libraryPath : libraryPath + ": " + detail);
      }
      Ros2csLogger.GetInstance().LogDebug(() => "Loaded library: " + libraryPath);
      return ptr;
    }

    private IntPtr LoadLibraryByName(string libraryFileName)
    {
      GlobalVariables.Snapshot settings = GlobalVariables.GetSnapshot();
      if (settings.PreloadLibrary)
      {
        CheckPreloadLibraries(settings);
      }
      return Load(libraryFileName, settings.AbsolutePath);
    }

    public IntPtr LoadLibrary(string fileName)
    {
      string libraryName = "lib" + fileName + "_native.dylib";
      return LoadLibraryByName(libraryName);
    }

    public IntPtr LoadLibraryNoSuffix(string fileName)
    {
      string libraryName = "lib" + fileName + ".dylib";
      return LoadLibraryByName(libraryName);
    }
  }
}
