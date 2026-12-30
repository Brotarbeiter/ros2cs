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
// - Made native loader settings an atomic snapshot and applied them on macOS.
// - Added Windows registered native directories and normalized path deduplication.
// - Split loader configuration out of DllLoadUtils.cs for maintainability.

using System;
using System.IO;
using System.Threading;

namespace ROS2
{
  /// <summary>
  /// Global native library loader settings shared by platform loader implementations.
  /// </summary>
  /// <remarks>
  /// Settings are read as an immutable snapshot by each load operation. Apply all
  /// loader settings before the first native library load to avoid mixed behavior
  /// across already-loaded assemblies.
  /// </remarks>
  public class GlobalVariables
  {
    private static readonly string[] EmptyRegisteredNativeLibraryDirectories = new string[0];
    private static Snapshot settings = new Snapshot(false, "", "", EmptyRegisteredNativeLibraryDirectories);
    private static readonly object settingsMutex = new object();

    /// <summary>Whether a native dependency should be preloaded before loading ros2cs libraries.</summary>
    public static bool preloadLibrary
    {
      get { return GetSnapshot().PreloadLibrary; }
      set
      {
        lock (settingsMutex)
        {
          Snapshot current = GetSnapshot();
          SetSnapshot(new Snapshot(value, current.PreloadLibraryName, current.AbsolutePath, current.RegisteredNativeLibraryDirectories));
        }
      }
    }

    /// <summary>Native dependency name used when <see cref="preloadLibrary"/> is enabled.</summary>
    public static string preloadLibraryName
    {
      get { return GetSnapshot().PreloadLibraryName; }
      set
      {
        lock (settingsMutex)
        {
          Snapshot current = GetSnapshot();
          SetSnapshot(new Snapshot(current.PreloadLibrary, value, current.AbsolutePath, current.RegisteredNativeLibraryDirectories));
        }
      }
    }

    /// <summary>
    /// Optional absolute directory path combined with the library file name.
    /// </summary>
    /// <remarks>
    /// A trailing directory separator (for example <c>/opt/ros/jazzy/lib/</c>) is optional;
    /// the loader combines the directory and library file name via <see cref="Path.Combine(string, string)"/>.
    /// If the combined path does not identify an existing library, the loader retries
    /// with the bare file name using the platform default search paths. On Windows, that
    /// retry searches the application directory, the system directory and fully qualified
    /// <c>PATH</c> entries, never the current directory. An existing explicit candidate that
    /// fails to load is reported without a same-name fallback.
    /// </remarks>
    public static string absolutePath
    {
      get { return GetSnapshot().AbsolutePath; }
      set
      {
        lock (settingsMutex)
        {
          Snapshot current = GetSnapshot();
          SetSnapshot(new Snapshot(current.PreloadLibrary, current.PreloadLibraryName, value, current.RegisteredNativeLibraryDirectories));
        }
      }
    }

    /// <summary>
    /// Register an explicit native-plugin directory for the Windows desktop loader.
    /// </summary>
    /// <remarks>
    /// Directories are normalized, de-duplicated case-insensitively, and kept in
    /// registration order. Register all directories before the first native load.
    /// </remarks>
    public static void RegisterNativeLibraryDirectory(string directory)
    {
      string normalizedDirectory = NormalizeNativeLibraryDirectory(directory);
      lock (settingsMutex)
      {
        Snapshot current = GetSnapshot();
        foreach (string registeredDirectory in current.RegisteredNativeLibraryDirectories)
        {
          if (String.Equals(registeredDirectory, normalizedDirectory, StringComparison.OrdinalIgnoreCase))
          {
            return;
          }
        }

        string[] updatedDirectories = new string[current.RegisteredNativeLibraryDirectories.Length + 1];
        Array.Copy(current.RegisteredNativeLibraryDirectories, updatedDirectories, current.RegisteredNativeLibraryDirectories.Length);
        updatedDirectories[updatedDirectories.Length - 1] = normalizedDirectory;
        SetSnapshot(new Snapshot(current.PreloadLibrary, current.PreloadLibraryName, current.AbsolutePath, updatedDirectories));
      }
    }

    /// <summary>Return a defensive copy of the registered native-plugin directories.</summary>
    public static string[] GetRegisteredNativeLibraryDirectories()
    {
      return CopyRegisteredNativeLibraryDirectories(GetSnapshot().RegisteredNativeLibraryDirectories);
    }

    internal sealed class Snapshot
    {
      internal readonly bool PreloadLibrary;
      internal readonly string PreloadLibraryName;
      internal readonly string AbsolutePath;
      internal readonly string[] RegisteredNativeLibraryDirectories;

      internal Snapshot(bool preloadLibrary, string preloadLibraryName, string absolutePath, string[] registeredNativeLibraryDirectories)
      {
        PreloadLibrary = preloadLibrary;
        PreloadLibraryName = preloadLibraryName ?? "";
        AbsolutePath = absolutePath ?? "";
        RegisteredNativeLibraryDirectories = CopyRegisteredNativeLibraryDirectories(registeredNativeLibraryDirectories);
      }
    }

    internal static Snapshot GetSnapshot()
    {
      return Volatile.Read(ref settings);
    }

    /// <summary>Atomically replace all native loader settings.</summary>
    public static void SetLoaderSettings(bool preloadLibrary, string preloadLibraryName, string absolutePath)
    {
      lock (settingsMutex)
      {
        SetSnapshot(new Snapshot(preloadLibrary, preloadLibraryName, absolutePath, EmptyRegisteredNativeLibraryDirectories));
      }
    }

    private static string NormalizeNativeLibraryDirectory(string directory)
    {
      if (String.IsNullOrWhiteSpace(directory))
      {
        throw new ArgumentException("Native library directory cannot be empty.", nameof(directory));
      }

      string normalizedDirectory = Path.GetFullPath(directory);
      string rootDirectory = Path.GetPathRoot(normalizedDirectory);
      int endIndex = normalizedDirectory.Length;
      while (endIndex > rootDirectory.Length &&
        (normalizedDirectory[endIndex - 1] == Path.DirectorySeparatorChar || normalizedDirectory[endIndex - 1] == Path.AltDirectorySeparatorChar))
      {
        endIndex--;
      }
      return endIndex == normalizedDirectory.Length ? normalizedDirectory : normalizedDirectory.Substring(0, endIndex);
    }

    private static string[] CopyRegisteredNativeLibraryDirectories(string[] directories)
    {
      if (directories == null || directories.Length == 0)
      {
        return new string[0];
      }

      string[] copy = new string[directories.Length];
      Array.Copy(directories, copy, directories.Length);
      return copy;
    }

    private static void SetSnapshot(Snapshot snapshot)
    {
      Volatile.Write(ref settings, snapshot);
    }
  }
}
