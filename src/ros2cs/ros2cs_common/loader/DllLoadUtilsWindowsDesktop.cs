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
// - Unified Windows exact loads with GetFileAttributesW probing, LOAD_WITH_ALTERED_SEARCH_PATH,
//   module identity verification, and structured NativeLibraryLoadError diagnostics.
// - Replaced bare-name LoadLibraryW fallback with exact application/system/PATH search.
// - Split Windows desktop loader out of DllLoadUtils.cs for maintainability.

using System;
using System.IO;
using System.Runtime.InteropServices;

namespace ROS2
{
  /// <summary>Native library loader for Windows desktop processes.</summary>
  /// <remarks>
  /// Exact candidates (absolute path and registered directories) load through one path:
  /// extended-length name, <c>GetFileAttributesW</c> probe, <c>LoadLibraryExW</c> with
  /// <c>LOAD_WITH_ALTERED_SEARCH_PATH</c> so same-directory imports resolve from the library's
  /// own directory, and module identity checks. A name not found there is searched as exact
  /// candidates in the application directory, the system directory and the fully qualified
  /// <c>PATH</c> entries, in that order; the current directory and relative <c>PATH</c> entries
  /// are never searched.
  /// All loads through this class are serialized by one lock.
  /// </remarks>
  public partial class DllLoadUtilsWindowsDesktop : DllLoadUtils
  {
    private const uint LoadWithAlteredSearchPath = 0x00000008;
    private const uint GetModuleHandleExFlagUnchangedRefcount = 0x00000002;
    private const uint InvalidFileAttributes = 0xFFFFFFFF;
    private const uint FileAttributeDirectory = 0x00000010;
    private const int ErrorFileNotFound = 2;
    private const int ErrorPathNotFound = 3;

    [DllImport("kernel32.dll", EntryPoint = "LoadLibraryExW", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
    private static extern IntPtr LoadLibraryExW([MarshalAs(UnmanagedType.LPWStr)] string fileName, IntPtr file, uint flags);

    [DllImport("kernel32.dll", EntryPoint = "GetFileAttributesW", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
    private static extern uint GetFileAttributesW([MarshalAs(UnmanagedType.LPWStr)] string fileName);

    [DllImport("kernel32.dll", EntryPoint = "GetModuleHandleExW", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    private static extern bool GetModuleHandleExW(uint flags, [MarshalAs(UnmanagedType.LPWStr)] string moduleName, out IntPtr module);

    [DllImport("kernel32.dll", EntryPoint = "GetModuleFileNameW", CharSet = CharSet.Unicode, SetLastError = true, ExactSpelling = true)]
    private static extern uint GetModuleFileNameW(IntPtr module, [Out] char[] fileName, uint size);

    [DllImport("kernel32.dll", SetLastError = true, ExactSpelling = true)]
    private static extern int FreeLibrary(IntPtr handle);

    [DllImport("kernel32.dll", SetLastError = true, ExactSpelling = true)]
    private static extern IntPtr GetProcAddress(IntPtr handle, string procedureName);

    private static string preloadedLibraryKey = "";
    private static NativeLibraryHandle preloadedLibraryHandle = null;
    private static readonly object preloadMutex = new object();
    private static readonly object loadMutex = new object();

    private IntPtr LoadLibraryByName(string libraryName)
    {
      GlobalVariables.Snapshot settings = GlobalVariables.GetSnapshot();
      if (settings.PreloadLibrary)
      {
        CheckPreloadLibraries(settings);
      }

      return LoadWithFallback(libraryName, settings);
    }

    private void CheckPreloadLibraries(GlobalVariables.Snapshot settings)
    {
      string preloadKey = GetPreloadKey(settings);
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

        IntPtr libPtr = LoadWithFallback(settings.PreloadLibraryName, settings);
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

    private static IntPtr LoadWithFallback(string libraryName, GlobalVariables.Snapshot settings)
    {
      if (!String.IsNullOrEmpty(settings.AbsolutePath))
      {
        string candidate = ToExtendedLengthPath(Path.GetFullPath(ApplyAbsolutePath(settings.AbsolutePath, libraryName)));
        if (ProbeCandidate(candidate))
        {
          return LoadExactLibrary(candidate);
        }
        Ros2csLogger.GetInstance().LogDebug(() => "Could not find " + candidate + ". Fallback to " + libraryName);
      }

      foreach (string directory in settings.RegisteredNativeLibraryDirectories)
      {
        string candidate = BuildRegisteredLibraryPath(directory, libraryName);
        if (ProbeCandidate(candidate))
        {
          // An existing exact candidate must either load or fail visibly; never fall back to a same-name DLL.
          return LoadExactLibrary(candidate);
        }
      }

      return LoadByName(libraryName);
    }

    /// <summary>
    /// Load one exact extended-length path and verify that the process holds exactly this module
    /// under its file name.
    /// </summary>
    private static IntPtr LoadExactLibrary(string candidatePath, uint loadFlags = LoadWithAlteredSearchPath)
    {
      string moduleName = GetFileName(candidatePath);
      // Logger callbacks are application code, so they never run under the loader lock.
      Ros2csLogger.GetInstance().LogDebug(() => "Loading library: " + candidatePath);
      lock (loadMutex)
      {
        string loadedPath = GetLoadedModulePath(moduleName);
        if (loadedPath != null && !IsSameModulePath(loadedPath, candidatePath))
        {
          throw new NativeLibraryLoadError(candidatePath, NativeLibraryLoadStage.Identity, 0,
            "a module named " + moduleName + " is already loaded from " + loadedPath +
            "; remove the conflicting library or restart the process");
        }

        IntPtr handle = LoadLibraryExW(candidatePath, IntPtr.Zero, loadFlags);
        if (handle == IntPtr.Zero)
        {
          throw new NativeLibraryLoadError(candidatePath, NativeLibraryLoadStage.Load, Marshal.GetLastWin32Error());
        }

        bool verified = false;
        try
        {
          string actualPath = GetModulePath(handle);
          IntPtr byName;
          bool nameResolves = GetModuleHandleExW(GetModuleHandleExFlagUnchangedRefcount, moduleName, out byName);
          if (!IsSameModulePath(actualPath, candidatePath) || !nameResolves || byName != handle)
          {
            throw new NativeLibraryLoadError(candidatePath, NativeLibraryLoadStage.Identity, 0,
              "the loaded module resolved to " + actualPath + " and the name " + moduleName +
              (nameResolves ? " resolves to another module" : " does not resolve"));
          }
          verified = true;
          return handle;
        }
        finally
        {
          if (!verified)
          {
            FreeLibrary(handle);
          }
        }
      }
    }

    private static IntPtr LoadByName(string libraryName)
    {
      string applicationDirectory = Path.GetDirectoryName(GetModulePath(IntPtr.Zero));
      var skippedCandidates = new System.Collections.Generic.List<string>();
      foreach (string directory in GetSearchDirectories(
        applicationDirectory, Environment.SystemDirectory, Environment.GetEnvironmentVariable("PATH")))
      {
        string candidate = ToSearchCandidatePath(BuildRegisteredLibraryPath(directory, libraryName));
        string skipReason;
        if (ProbeSearchCandidate(candidate, out skipReason))
        {
          // Imports keep the standard search order (PATH order) of the previous LoadLibraryW fallback,
          // so a host that prepends its plugin directory to PATH still provides them. That search cannot
          // resolve imports from a directory at or above MAX_PATH, so those load with the altered search path.
          bool extendedLength = candidate.StartsWith(@"\\?\", StringComparison.Ordinal);
          return LoadExactLibrary(candidate, extendedLength ? LoadWithAlteredSearchPath : 0u);
        }
        if (skipReason != null)
        {
          skippedCandidates.Add(candidate + " (" + skipReason + ")");
          Ros2csLogger.GetInstance().LogDebug(() => "Skipped library search candidate " + candidate + ": " + skipReason);
        }
      }
      throw new UnsatisfiedLinkError(libraryName +
        ": not found in the configured directories, the application directory, the system directory or the fully qualified PATH entries" +
        (skippedCandidates.Count == 0 ? "" : "; skipped candidates: " + String.Join("; ", skippedCandidates.ToArray())));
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
