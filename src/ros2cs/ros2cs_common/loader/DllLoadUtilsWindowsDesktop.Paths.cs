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
// - Split Windows desktop path normalization, candidate probing, and module-path helpers into a partial file.

using System;
using System.ComponentModel;
using System.IO;
using System.Runtime.InteropServices;

namespace ROS2
{
  public partial class DllLoadUtilsWindowsDesktop
  {
    /// <summary>Whether a <c>GetFileAttributesW</c> error means the candidate does not exist.</summary>
    internal static bool IsMissingCandidateError(int win32Error)
    {
      return win32Error == ErrorFileNotFound || win32Error == ErrorPathNotFound;
    }

    /// <summary>Returns true for an existing file, false for a missing one, and throws for any other probe result.</summary>
    private static bool ProbeCandidate(string candidatePath)
    {
      uint attributes = GetFileAttributesW(candidatePath);
      if (attributes == InvalidFileAttributes)
      {
        int error = Marshal.GetLastWin32Error();
        if (IsMissingCandidateError(error))
        {
          return false;
        }
        throw new NativeLibraryLoadError(candidatePath, NativeLibraryLoadStage.Probe, error);
      }
      if ((attributes & FileAttributeDirectory) != 0)
      {
        throw new NativeLibraryLoadError(candidatePath, NativeLibraryLoadStage.Probe, 0, "the candidate is a directory");
      }
      return true;
    }

    /// <summary>
    /// Directories searched for a bare library name: the application directory, the system directory,
    /// then each fully qualified <c>PATH</c> entry in order.
    /// </summary>
    /// <remarks>
    /// Unlike <c>LoadLibraryW</c>, this never searches the current directory. Empty, relative,
    /// drive-relative and malformed <c>PATH</c> entries are skipped, because they would resolve
    /// against the current directory.
    /// </remarks>
    internal static string[] GetSearchDirectories(string applicationDirectory, string systemDirectory, string pathVariable)
    {
      var directories = new System.Collections.Generic.List<string>();
      AddSearchDirectory(directories, applicationDirectory);
      AddSearchDirectory(directories, systemDirectory);
      foreach (string entry in (pathVariable ?? "").Split(';'))
      {
        AddSearchDirectory(directories, entry.Trim().Trim('"'));
      }
      return directories.ToArray();
    }

    private static void AddSearchDirectory(System.Collections.Generic.List<string> directories, string directory)
    {
      if (!IsFullyQualifiedPath(directory))
      {
        return;
      }
      try
      {
        directories.Add(Path.GetFullPath(directory));
      }
      catch (ArgumentException)
      {
      }
      catch (NotSupportedException)
      {
      }
      catch (PathTooLongException)
      {
      }
    }

    private static bool IsFullyQualifiedPath(string path)
    {
      if (String.IsNullOrEmpty(path))
      {
        return false;
      }
      if (path.StartsWith(@"\\", StringComparison.Ordinal) || path.StartsWith("//", StringComparison.Ordinal))
      {
        return true;
      }
      return path.Length >= 3 && Char.IsLetter(path[0]) && path[1] == ':' && (path[2] == '\\' || path[2] == '/');
    }

    /// <summary>
    /// Use the plain path below MAX_PATH. The Windows loader keys modules by the path string, so an
    /// extended-length name would map a second copy of a module that imports or the system already
    /// loaded under its plain path.
    /// </summary>
    internal static string ToSearchCandidatePath(string extendedLengthPath)
    {
      string plain = StripExtendedLengthPrefix(extendedLengthPath);
      return plain.Length < 260 ? plain : extendedLengthPath;
    }

    /// <summary>
    /// Probe one search candidate. Unlike configured candidates, an unusable search candidate is skipped,
    /// as the Windows loader skips it; <paramref name="skipReason"/> carries the Win32 error or the
    /// directory case for diagnostics and stays null for a missing file.
    /// </summary>
    private static bool ProbeSearchCandidate(string candidatePath, out string skipReason)
    {
      skipReason = null;
      uint attributes = GetFileAttributesW(candidatePath);
      if (attributes == InvalidFileAttributes)
      {
        int error = Marshal.GetLastWin32Error();
        if (!IsMissingCandidateError(error))
        {
          skipReason = "Win32 error " + error + " (" + new Win32Exception(error).Message + ")";
        }
        return false;
      }
      if ((attributes & FileAttributeDirectory) != 0)
      {
        skipReason = "the candidate is a directory";
        return false;
      }
      return true;
    }

    private static string GetLoadedModulePath(string moduleName)
    {
      IntPtr module;
      // Take a reference so another thread's FreeLibrary cannot unload the module while its path is read.
      if (!GetModuleHandleExW(0, moduleName, out module))
      {
        return null;
      }
      try
      {
        return GetModulePath(module);
      }
      finally
      {
        FreeLibrary(module);
      }
    }

    private static string GetModulePath(IntPtr module)
    {
      for (uint capacity = 260; capacity <= 65536; capacity *= 2)
      {
        var buffer = new char[capacity];
        uint length = GetModuleFileNameW(module, buffer, capacity);
        if (length == 0)
        {
          throw new Win32Exception(Marshal.GetLastWin32Error());
        }
        if (length < capacity)
        {
          return new string(buffer, 0, (int)length);
        }
      }
      throw new PathTooLongException("Module path exceeds 65536 characters.");
    }

    /// <summary>Compare two module paths, ignoring extended-length prefixes, separators and case.</summary>
    internal static bool IsSameModulePath(string left, string right)
    {
      return String.Equals(StripExtendedLengthPrefix(left), StripExtendedLengthPrefix(right), StringComparison.OrdinalIgnoreCase);
    }

    private static string StripExtendedLengthPrefix(string path)
    {
      string normalized = path.Replace('/', '\\');
      if (normalized.StartsWith(@"\\?\UNC\", StringComparison.OrdinalIgnoreCase))
      {
        return @"\\" + normalized.Substring(8);
      }
      if (normalized.StartsWith(@"\\?\", StringComparison.Ordinal))
      {
        return normalized.Substring(4);
      }
      return normalized;
    }

    private static string GetFileName(string path)
    {
      int separator = path.LastIndexOfAny(new[] { '\\', '/' });
      return separator < 0 ? path : path.Substring(separator + 1);
    }

    /// <summary>
    /// Build the exact extended-length candidate used for a registered Windows plugin directory.
    /// </summary>
    public static string BuildRegisteredLibraryPath(string directory, string libraryName)
    {
      if (String.IsNullOrWhiteSpace(directory))
      {
        throw new ArgumentException("Native library directory cannot be empty.", nameof(directory));
      }
      if (String.IsNullOrWhiteSpace(libraryName) || Path.IsPathRooted(libraryName))
      {
        throw new ArgumentException("Native library name must be a relative file name.", nameof(libraryName));
      }

      return ToExtendedLengthPath(Path.Combine(directory, libraryName));
    }

    private static string GetPreloadKey(GlobalVariables.Snapshot settings)
    {
      return settings.AbsolutePath + "|" + settings.PreloadLibraryName + "|" + String.Join("|", settings.RegisteredNativeLibraryDirectories);
    }

    private static string ToExtendedLengthPath(string path)
    {
      if (path.StartsWith(@"\\?\", StringComparison.OrdinalIgnoreCase))
      {
        return path;
      }
      if (path.StartsWith(@"\\", StringComparison.Ordinal))
      {
        return @"\\?\UNC\" + path.Substring(2);
      }
      return @"\\?\" + path;
    }

    private static string ApplyAbsolutePath(string absolutePath, string libraryName)
    {
      return String.IsNullOrEmpty(absolutePath) ? libraryName : Path.Combine(absolutePath, libraryName);
    }
  }
}
