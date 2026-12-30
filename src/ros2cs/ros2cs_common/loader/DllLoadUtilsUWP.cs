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
// - Combined GlobalVariables.absolutePath with library names via Path.Combine.
// - Split UWP loader implementation out of DllLoadUtils.cs for maintainability.

using System;
using System.ComponentModel;
using System.IO;
using System.Runtime.InteropServices;

namespace ROS2
{
  /// <summary>Native library loader for Universal Windows Platform packaged applications.</summary>
  public class DllLoadUtilsUWP : DllLoadUtils
  {
    [DllImport("api-ms-win-core-libraryloader-l2-1-0.dll", SetLastError = true, ExactSpelling = true)]
    private static extern IntPtr LoadPackagedLibrary([MarshalAs(UnmanagedType.LPWStr)] string fileName, int reserved = 0);

    [DllImport("api-ms-win-core-libraryloader-l1-2-0.dll", SetLastError = true, ExactSpelling = true)]
    private static extern int FreeLibrary(IntPtr handle);

    [DllImport("api-ms-win-core-libraryloader-l1-2-0.dll", SetLastError = true, ExactSpelling = true)]
    private static extern IntPtr GetProcAddress(IntPtr handle, string procedureName);

    private static string preloadedLibraryKey = "";
    private static NativeLibraryHandle preloadedLibraryHandle = null;
    private static readonly object preloadMutex = new object();

    private static string LastLoadErrorMessage(string libraryName)
    {
      int errorCode = Marshal.GetLastWin32Error();
      return libraryName + ": Win32 error " + errorCode + " (" + new Win32Exception(errorCode).Message + ")";
    }

    private IntPtr LoadExactLibrary(string libraryName)
    {
      Ros2csLogger.GetInstance().LogDebug(() => "Loading packaged library: " + libraryName);
      IntPtr ptr = LoadPackagedLibrary(libraryName);
      if (ptr == IntPtr.Zero)
      {
        throw new UnsatisfiedLinkError(LastLoadErrorMessage(libraryName));
      }
      return ptr;
    }

    private IntPtr LoadLibraryByName(string libraryName)
    {
      GlobalVariables.Snapshot settings = GlobalVariables.GetSnapshot();
      if (settings.PreloadLibrary)
      {
        CheckPreloadLibraries(settings);
      }

      return LoadWithFallback(libraryName, settings.AbsolutePath);
    }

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

        IntPtr libPtr = LoadWithFallback(settings.PreloadLibraryName, settings.AbsolutePath);
        NativeLibraryHandle newHandle = NativeLibraryHandle.FromHandle(this, libPtr);
        NativeLibraryHandle oldHandle = preloadedLibraryHandle;
        preloadedLibraryHandle = newHandle;
        preloadedLibraryKey = preloadKey;

        if (oldHandle != null)
        {
          oldHandle.Dispose();
        }
      }
    }

    private IntPtr LoadWithFallback(string libraryName, string absolutePath)
    {
      if (!String.IsNullOrEmpty(absolutePath))
      {
        string libraryPath = ApplyAbsolutePath(absolutePath, libraryName);
        IntPtr ptr = LoadPackagedLibrary(libraryPath);
        if (ptr != IntPtr.Zero)
        {
          return ptr;
        }

        int errorCode = Marshal.GetLastWin32Error();
        Ros2csLogger.GetInstance().LogDebug(() => "Could not find " + libraryPath + ": Win32 error " + errorCode + ". Fallback to " + libraryName);
      }

      return LoadExactLibrary(libraryName);
    }

    private static string ApplyAbsolutePath(string absolutePath, string libraryName)
    {
      return String.IsNullOrEmpty(absolutePath) ? libraryName : Path.Combine(absolutePath, libraryName);
    }

    void DllLoadUtils.FreeLibrary(IntPtr handle)
    {
      if (handle != IntPtr.Zero)
      {
        FreeLibrary(handle);
      }
    }

    IntPtr DllLoadUtils.GetProcAddress(IntPtr dllHandle, string name)
    {
      IntPtr ptr = GetProcAddress(dllHandle, name);
      if (ptr == IntPtr.Zero)
      {
        throw new EntryPointNotFoundException(name);
      }
      return ptr;
    }

    IntPtr DllLoadUtils.LoadLibrary(string fileName)
    {
      string libraryName = fileName + "_native.dll";
      return LoadLibraryByName(libraryName);
    }

    IntPtr DllLoadUtils.LoadLibraryNoSuffix(string fileName)
    {
      string libraryName = fileName + ".dll";
      return LoadLibraryByName(libraryName);
    }
  }
}
