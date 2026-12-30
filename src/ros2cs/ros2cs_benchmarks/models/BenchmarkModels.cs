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
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Threading;
using ROS2;

namespace Ros2csSpinBenchmarks
{
  internal sealed class BenchmarkState
  {
    internal readonly int EntityCount;
    internal readonly string LoadProfile;
    internal readonly List<ISubscription<std_msgs.msg.Int64>> Subscriptions =
      new List<ISubscription<std_msgs.msg.Int64>>();
    internal readonly List<Publisher<std_msgs.msg.Int64>> Publishers =
      new List<Publisher<std_msgs.msg.Int64>>();
    internal readonly List<std_msgs.msg.Int64> Messages = new List<std_msgs.msg.Int64>();
    internal readonly List<int> ActiveEntityIndices = new List<int>();
    internal readonly ConcurrentDictionary<long, long> PublishedAt =
      new ConcurrentDictionary<long, long>();
    internal readonly List<double> LatenciesMs = new List<double>();
    internal readonly object LatencyLock = new object();
    internal readonly List<double> SpinDurationMs;
    internal readonly object SpinDurationLock = new object();
    internal long Sequence;
    internal long PublishedMessages;
    internal long ReceivedMessages;
    internal long SpinCalls;
    internal long DrainSpinCalls;
    internal long SpinDurationCapacityExpansions;
    internal long SpinAllocatedBytes;

    internal void RecordSpinDuration(long stopwatchTicks)
    {
      double durationMs = Ros2csSpinBenchmark.ToMilliseconds(stopwatchTicks);
      lock (SpinDurationLock)
      {
        if (SpinDurationMs.Count == SpinDurationMs.Capacity)
        {
          SpinDurationCapacityExpansions++;
        }
        SpinDurationMs.Add(durationMs);
      }
    }

    internal bool HasActivePublishers
    {
      get { return Publishers.Count > 0; }
    }

    internal BenchmarkState(int entityCount, string loadProfile, int spinDurationCapacity)
    {
      EntityCount = entityCount;
      LoadProfile = loadProfile;
      SpinDurationMs = new List<double>(Math.Max(0, spinDurationCapacity));
    }

    internal bool IsActive(int index)
    {
      if (LoadProfile == "idle")
      {
        return false;
      }
      if (LoadProfile == "few-active")
      {
        return index < Math.Max(1, EntityCount / 100);
      }
      return true;
    }

    internal bool ShouldPublish(int iteration)
    {
      return LoadProfile == "high" ||
        LoadProfile == "few-active" ||
        (LoadProfile == "low" && iteration % 10 == 0);
    }

    internal void ResetMeasurement()
    {
      PublishedAt.Clear();
      lock (LatencyLock)
      {
        LatenciesMs.Clear();
      }
      lock (SpinDurationLock)
      {
        SpinDurationMs.Clear();
      }
      Interlocked.Exchange(ref PublishedMessages, 0);
      Interlocked.Exchange(ref ReceivedMessages, 0);
      Interlocked.Exchange(ref SpinCalls, 0);
      Interlocked.Exchange(ref DrainSpinCalls, 0);
      Interlocked.Exchange(ref SpinDurationCapacityExpansions, 0);
      Interlocked.Exchange(ref SpinAllocatedBytes, 0);
    }
  }

  internal sealed class BenchmarkRun
  {
    internal readonly BenchmarkMetrics Metrics;
    internal readonly long ProcessPrivateMemoryStartBytes;

    internal BenchmarkRun(BenchmarkMetrics metrics, long processPrivateMemoryStartBytes)
    {
      Metrics = metrics;
      ProcessPrivateMemoryStartBytes = processPrivateMemoryStartBytes;
    }
  }

  internal sealed class BenchmarkResult
  {
    public int SchemaVersion { get; set; }
    public DateTimeOffset TimestampUtc { get; set; }
    public string Status { get; set; }
    public string StatusReason { get; set; }
    public string Commit { get; set; }
    public string SourceDirty { get; set; }
    public string SourceRoot { get; set; }
    public string Distro { get; set; }
    public string Rmw { get; set; }
    public string Os { get; set; }
    public string Cpu { get; set; }
    public string CpuArchitecture { get; set; }
    public int LogicalProcessorCount { get; set; }
    public string Mode { get; set; }
    public string EffectiveMode { get; set; }
    public int EntityCount { get; set; }
    public string LoadProfile { get; set; }
    public int WarmupIterations { get; set; }
    public int Iterations { get; set; }
    public string ShutdownScope { get; set; }
    public BenchmarkMetrics Metrics { get; set; }
  }

  internal sealed class BenchmarkMetrics
  {
    public double AllocationBytesPerSpin { get; set; }
    public long WorkloadAllocatedBytes { get; set; }
    public long SpinCalls { get; set; }
    public long DrainSpinCalls { get; set; }
    public long SpinDurationSampleCount { get; set; }
    public long SpinDurationCapacityExpansions { get; set; }
    public double CpuSeconds { get; set; }
    public double CpuPercent { get; set; }
    public double ThroughputMessagesPerSecond { get; set; }
    public double? LatencyP50Ms { get; set; }
    public double? LatencyP95Ms { get; set; }
    public double? LatencyP99Ms { get; set; }
    public double? SpinDurationP50Ms { get; set; }
    public double? SpinDurationP95Ms { get; set; }
    public double? SpinDurationP99Ms { get; set; }
    public double CreateLatencyMs { get; set; }
    public double RemoveLatencyMs { get; set; }
    public double ShutdownLatencyMs { get; set; }
    public long? ProcessPrivateMemoryStartBytes { get; set; }
    public long? ProcessPrivateMemoryEndBytes { get; set; }
  }
}
