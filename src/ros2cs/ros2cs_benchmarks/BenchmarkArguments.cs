// Copyright 2026 Jianbin Liu.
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

using System;

namespace Ros2csSpinBenchmarks
{
  internal sealed class BenchmarkArguments
  {
    internal string Distro;
    internal string Mode = "wait-set";
    internal int EntityCount = 1;
    internal string LoadProfile = "idle";
    internal int WarmupIterations = 100;
    internal int Iterations = 1000;
    internal string OutputPath = "ros2cs_spin_benchmark.json";
    internal bool ShowHelp;

    internal static BenchmarkArguments Parse(string[] args)
    {
      var result = new BenchmarkArguments
      {
        Distro = Environment.GetEnvironmentVariable("ROS_DISTRO") ?? "unknown"
      };

      for (int i = 0; i < args.Length; i++)
      {
        string value;
        switch (args[i])
        {
          case "--help":
          case "-h":
            result.ShowHelp = true;
            break;
          case "--distro":
            result.Distro = NextValue(args, ref i, "--distro");
            break;
          case "--mode":
            result.Mode = NextValue(args, ref i, "--mode").ToLowerInvariant();
            break;
          case "--entities":
            value = NextValue(args, ref i, "--entities");
            result.EntityCount = ParsePositiveInt(value, "--entities");
            break;
          case "--load":
            result.LoadProfile = NextValue(args, ref i, "--load").ToLowerInvariant();
            break;
          case "--warmup":
            value = NextValue(args, ref i, "--warmup");
            result.WarmupIterations = ParseNonNegativeInt(value, "--warmup");
            break;
          case "--iterations":
            value = NextValue(args, ref i, "--iterations");
            result.Iterations = ParsePositiveInt(value, "--iterations");
            break;
          case "--output":
            result.OutputPath = NextValue(args, ref i, "--output");
            break;
          default:
            throw new ArgumentException("Unknown argument: " + args[i]);
        }
      }

      if (result.ShowHelp)
      {
        return result;
      }
      if (String.IsNullOrWhiteSpace(result.Distro))
      {
        throw new ArgumentException("--distro must not be empty");
      }
      if (result.Mode != "wait-set" && result.Mode != "direct")
      {
        throw new ArgumentException("--mode must be wait-set or direct");
      }
      if (result.LoadProfile != "idle" && result.LoadProfile != "low" &&
          result.LoadProfile != "high" && result.LoadProfile != "few-active")
      {
        throw new ArgumentException("--load must be idle, low, high, or few-active");
      }
      return result;
    }

    private static string NextValue(string[] args, ref int index, string option)
    {
      if (index + 1 >= args.Length)
      {
        throw new ArgumentException(option + " requires a value");
      }
      return args[++index];
    }

    private static int ParsePositiveInt(string value, string option)
    {
      if (!Int32.TryParse(value, out int parsed) || parsed <= 0)
      {
        throw new ArgumentException(option + " must be a positive integer");
      }
      return parsed;
    }

    private static int ParseNonNegativeInt(string value, string option)
    {
      if (!Int32.TryParse(value, out int parsed) || parsed < 0)
      {
        throw new ArgumentException(option + " must be a non-negative integer");
      }
      return parsed;
    }
  }
}
