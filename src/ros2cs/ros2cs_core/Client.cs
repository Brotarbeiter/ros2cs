// Copyright 2019-2021 Robotec.ai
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
// - Added node-owned disposal path and graceful request cancellation.
// - Reworked client handle and options ownership.
// - Added response cleanup and spin callback reentry guard.
// - Added timeout-capable synchronous calls and removed exception-driven cancellation lookup.
// - Made disposal state volatile for node/entity visibility.
// - Releases native options and suppresses finalization when construction fails.
// - Split request dispatch and PendingTasksView into partial files under client/.

using System;
using System.Collections;
using System.Diagnostics;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using ROS2.Internal;

namespace ROS2
{
  /// <summary>Client with a topic, message types, and node-owned native lifetime.</summary>
  /// <remarks>Instances are created by <see cref="INode.CreateClient"/></remarks>
  /// <typeparam name="I">Message Type to be send</typeparam>
  /// <typeparam name="O">Message Type to be received</typeparam>
  public partial class Client<I, O> : IClient<I, O>, INodeChildEntity
    where I : Message, new()
    where O : Message, new()
  {
    /// <inheritdoc/>
    public string Topic { get { return topic; } }

    /// <inheritdoc/>
    public rcl_client_t Handle { get { return clientHandle; } }

    /// <inheritdoc/>
    public IReadOnlyDictionary<long, Task<O>> PendingRequests {get; private set;}

    /// <inheritdoc/>
    IReadOnlyDictionary<long, Task> IClientBase.PendingRequests {get { return (IReadOnlyDictionary<long, Task>)this.PendingRequests; }}

    private string topic;
    // Poll service graph discovery every 100 ms to balance discovery latency against CPU usage.
    private static readonly TimeSpan GraphPollInterval = TimeSpan.FromMilliseconds(100);

    /// <inheritdoc/>
    public object Mutex { get { return mutex; } }

    private object mutex = new object();

    /// <summary>
    /// Mapping from request id without Response to <see cref="TaskCompletionSource"/>.
    /// </summary>
    /// <remarks>
    /// The <see cref="TaskCompletionSource.Task"/> is stored separately so <see cref="Cancel"/>
    /// can remove entries by the task object exposed to callers. Internal callers that need both
    /// locks must acquire <c>mutex</c> before <c>Requests</c>.
    /// </remarks>
    private Dictionary<long, (TaskCompletionSource<O>, Task<O>)> Requests;
    private Dictionary<Task<O>, long> RequestSequencesByTask;

    private Ros2csLogger logger = Ros2csLogger.GetInstance();
    private int unknownResponseWarningLogged;

    // Native client/options handles are finalized before the owning node is finalized.
    private rcl_client_t clientHandle;

    private IntPtr clientOptions = IntPtr.Zero;
    private MessageInternals responseScratchMessage;

    // Keep the owning node reference so fini calls always use the current native node handle.
    private readonly Node node;

    /// <inheritdoc/>
    public bool IsDisposed { get { return disposed; } }
    private volatile bool disposed = false;

    /// <summary>
    /// Internal constructor for Client
    /// </summary>
    /// <remarks>Use <see cref="INode.CreateClient"/> to construct new Instances</remarks>
    internal Client(string pubTopic, Node node, QualityOfServiceProfile qos = null)
    {
      try
      {
        topic = pubTopic;
        this.node = node;

        Requests = new Dictionary<long, (TaskCompletionSource<O>, Task<O>)>();
        RequestSequencesByTask = new Dictionary<Task<O>, long>();
        PendingRequests = new PendingTasksView(Requests);

        using (var qosScope = new QosScope(qos, QosPresetProfile.SERVICES_DEFAULT))
        {
          clientOptions = NativeRclInterface.rclcs_client_create_options(qosScope.Handle);
          if (clientOptions == IntPtr.Zero)
          {
            throw new RuntimeError("Failed to create client options");
          }
        }

        IntPtr typeSupportHandle = MessageTypeSupportHelper.GetTypeSupportHandle<I>();

        clientHandle = NativeRcl.rcl_get_zero_initialized_client();
        Utils.CheckReturnEnum(NativeRcl.rcl_client_init(
                                ref clientHandle,
                                ref node.nodeHandle,
                                typeSupportHandle,
                                topic,
                                clientOptions));
      }
      catch
      {
        // A throwing constructor leaves no initialized native client; release options here and
        // prevent the finalizer from running rcl_client_fini on an uninitialized handle.
        disposed = true;
        GC.SuppressFinalize(this);
        if (clientOptions != IntPtr.Zero)
        {
          try
          {
            NativeRclInterface.rclcs_client_dispose_options(clientOptions);
          }
          finally
          {
            clientOptions = IntPtr.Zero;
          }
        }
        throw;
      }
    }

    ~Client()
    {
      Dispose(false, false);
    }

    /// <summary>Release the client and fail any still-pending requests.</summary>
    public void Dispose()
    {
      Dispose(true, true);
      GC.SuppressFinalize(this);
    }

    /// <summary>Release this client during node disposal without re-entering node removal.</summary>
    void INodeChildEntity.DisposeFromNode(bool disposing)
    {
      Dispose(disposing, false);
      if (disposing)
      {
        GC.SuppressFinalize(this);
      }
    }

    /// <summary>Shared client disposal path used by explicit disposal, node disposal, and finalization.</summary>
    private void Dispose(bool disposing, bool log)
    {
      if (!Ros2cs.TryEnterWaitSetMutex(disposing))
      {
        if (!disposing)
        {
          GC.ReRegisterForFinalize(this);
        }
        return;
      }

      List<Exception> disposeExceptions = null;
      List<TaskCompletionSource<O>> pendingSources = null;
      try
      {
        lock (mutex)
        {
          if (disposed)
          {
            return;
          }

          lock (Requests)
          {
            pendingSources = Requests.Values
              .Select(source => source.Item1)
              .ToList();
            Requests.Clear();
            RequestSequencesByTask.Clear();
          }

          try
          {
            if (!node.IsDisposed)
            {
              int ret = NativeRcl.rcl_client_fini(ref clientHandle, ref node.nodeHandle);
              if (disposing)
              {
                Utils.CheckReturnEnum(ret);
              }
            }
          }
          catch (Exception e)
          {
            if (disposing)
            {
              Utils.AddException(ref disposeExceptions, e);
            }
          }
          finally
          {
            try
            {
              if (clientOptions != IntPtr.Zero)
              {
                NativeRclInterface.rclcs_client_dispose_options(clientOptions);
              }
            }
            catch (Exception e)
            {
              if (disposing)
              {
                Utils.AddException(ref disposeExceptions, e);
              }
            }
            finally
            {
              try
              {
                if (responseScratchMessage != null)
                {
                  ((IDisposable)responseScratchMessage).Dispose();
                }
              }
              catch (Exception e)
              {
                if (disposing)
                {
                  Utils.AddException(ref disposeExceptions, e);
                }
              }
              finally
              {
                responseScratchMessage = null;
                clientOptions = IntPtr.Zero;
                disposed = true;
              }
            }
          }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }

      if (pendingSources != null)
      {
        ObjectDisposedException exception = new ObjectDisposedException("client has been disposed");
        foreach (TaskCompletionSource<O> source in pendingSources)
        {
          source.TrySetException(exception);
        }
      }

      if (disposing)
      {
        if (log)
        {
          logger.LogInfo("Client destroyed");
        }
        Utils.ThrowCollectedExceptions(disposeExceptions);
      }
    }

    /// <inheritdoc/>
    public bool IsServiceAvailable()
    {
      lock (mutex)
      {
        if (disposed || node.IsDisposed || !Ros2cs.Ok())
        {
          return false;
        }

        bool available = false;
        Utils.CheckReturnEnum(NativeRcl.rcl_service_server_is_available(
          ref node.nodeHandle,
          ref clientHandle,
          ref available
        ));
        return available;
      }
    }

    /// <inheritdoc/>
    public bool TryWaitForService(TimeSpan timeout)
    {
      if (timeout < TimeSpan.Zero)
      {
        throw new ArgumentOutOfRangeException(nameof(timeout));
      }

      Stopwatch timer = Stopwatch.StartNew();
      while (true)
      {
        if (IsServiceAvailable())
        {
          return true;
        }

        TimeSpan remaining = timeout - timer.Elapsed;
        if (remaining <= TimeSpan.Zero)
        {
          return false;
        }

        Thread.Sleep(remaining < GraphPollInterval ? remaining : GraphPollInterval);
      }
    }
  }
}
