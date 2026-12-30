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
// - Added response cleanup and spin callback reentry guard.
// - Added timeout-capable synchronous calls and removed exception-driven cancellation lookup.
// - Split request/response dispatch and cancellation paths into client/Client.Requests.cs.

using System;
using System.Threading;
using System.Threading.Tasks;
using ROS2.Internal;

namespace ROS2
{
  public partial class Client<I, O>
  {
    /// <inheritdoc/>
    public void TakeMessage()
    {
      MessageInternals msg = null;
      rcl_rmw_request_id_t requestHeader = default(rcl_rmw_request_id_t);
      RCLReturnEnum ret;
      lock (mutex)
      {
        if (disposed || !Ros2cs.Ok())
        {
          return;
        }

        msg = GetResponseMessage();
        ret = (RCLReturnEnum)NativeRcl.rcl_take_response(
          ref clientHandle,
          ref requestHeader,
          msg.Handle
        );
        if (ret != RCLReturnEnum.RCL_RET_CLIENT_TAKE_FAILED)
        {
          responseScratchMessage = null;
        }
      }

      if (ret == RCLReturnEnum.RCL_RET_CLIENT_TAKE_FAILED)
      {
        return;
      }

      if (ret != RCLReturnEnum.RCL_RET_OK)
      {
        ((IDisposable)msg).Dispose();
        Utils.CheckReturnEnum((int)ret);
        return;
      }

      bool processed = ProcessResponse(requestHeader.sequence_number, msg);
      if (!processed)
      {
        ((IDisposable)msg).Dispose();
      }
    }

    /// <summary>Return the reusable response wrapper used while probing for a response.</summary>
    private MessageInternals GetResponseMessage()
    {
      if (responseScratchMessage == null)
      {
        responseScratchMessage = CreateResponseMessage();
      }
      return responseScratchMessage;
    }

    /// <summary>Create a response message and validate its native-message interface.</summary>
    private MessageInternals CreateResponseMessage()
    {
      O msg = new O();
      try
      {
        return MessageTypeSupportHelper.AsMessageInternals(msg, nameof(msg));
      }
      catch
      {
        msg.Dispose();
        throw;
      }
    }

    /// <summary>
    /// Populates managed fields with native values and finishes the corresponding <see cref="Task"/>
    /// </summary>
    /// <param name="msg">Message that will be populated and used as the task result</param>
    /// <param name="sequence_number">sequence number received when sending the Request</param>
    /// <returns>True when the response matched a pending request and now owns the message.</returns>
    private bool ProcessResponse(long sequence_number, MessageInternals msg)
    {
      bool exists = false;
      (TaskCompletionSource<O>, Task<O>) source = default((TaskCompletionSource<O>, Task<O>));
      lock (Requests)
      {
        if (Requests.TryGetValue(sequence_number, out source))
        {
          exists = true;
          Requests.Remove(sequence_number);
          RequestSequencesByTask.Remove(source.Item2);
        }
      }
      if (exists)
      {
        try
        {
          msg.ReadNativeMessage();
          source.Item1.SetResult((O)msg);
          return true;
        }
        catch (Exception error)
        {
          source.Item1.TrySetException(error);
          return false;
        }
      }
      else
      {
        if (Interlocked.Exchange(ref unknownResponseWarningLogged, 1) == 0)
        {
          logger.LogWarning("Received response with unknown sequence number or after client disposal");
        }
        return false;
      }
    }

    /// <summary>
    /// Send a Request to the Service
    /// </summary>
    /// <param name="msg">Message to be send</param>
    /// <returns>sequence number of the Request</returns>
    private long SendRequest(I msg)
    {
      long sequence_number = default(long);
      MessageInternals msgInternals = MessageTypeSupportHelper.AsMessageInternals(msg, nameof(msg));
      msgInternals.WriteNativeMessage();
      Utils.CheckReturnEnum(
        NativeRcl.rcl_send_request(
          ref clientHandle,
          msgInternals.Handle,
          ref sequence_number
        )
      );
      return sequence_number;
    }

    /// <summary>
    /// Associate a task with a sequence number
    /// </summary>
    /// <param name="source">source used to control the <see cref="Task"/></param>
    /// <param name="sequence_number">sequence number received when sending the Request</param>
    /// <returns>The associated task.</returns>
    private Task<O> RegisterSource(TaskCompletionSource<O> source, long sequence_number)
    {
      Task<O> task = source.Task;
      lock (Requests)
      {
        Requests.Add(sequence_number, (source, task));
        RequestSequencesByTask.Add(task, sequence_number);
      }
      return task;
    }

    /// <inheritdoc/>
    public O Call(I msg)
    {
      if (Ros2cs.IsInSpinCallback)
      {
        // A blocking call from a spin callback would wait for the same spin loop that is currently busy.
        throw new InvalidOperationException("Synchronous Client.Call cannot be used from a spin callback; use CallAsync instead.");
      }

      var task = CallAsync(msg);
      return task.GetAwaiter().GetResult();
    }

    /// <inheritdoc/>
    public O Call(I msg, TimeSpan timeout)
    {
      if (Ros2cs.IsInSpinCallback)
      {
        // A blocking call from a spin callback would wait for the same spin loop that is currently busy.
        throw new InvalidOperationException("Synchronous Client.Call cannot be used from a spin callback; use CallAsync instead.");
      }

      var task = CallAsync(msg);
      var completedTask = Task.WhenAny(task, Task.Delay(timeout)).GetAwaiter().GetResult();
      if (!ReferenceEquals(completedTask, task))
      {
        bool cancelled = Cancel(task);
        if (!cancelled)
        {
          task.ContinueWith(
            completedResponseTask =>
            {
              if (completedResponseTask.Status == TaskStatus.RanToCompletion)
              {
                completedResponseTask.Result?.Dispose();
              }
            },
            CancellationToken.None,
            TaskContinuationOptions.ExecuteSynchronously,
            TaskScheduler.Default);
        }
        throw new TimeoutException("Timed out waiting for service response on topic '" + topic + "'");
      }
      return task.GetAwaiter().GetResult();
    }

    /// <inheritdoc/>
    public Task<O> CallAsync(I msg)
    {
      return CallAsync(msg, TaskCreationOptions.None);
    }

    /// <inheritdoc/>
    public Task<O> CallAsync(I msg, TaskCreationOptions options)
    {
      TaskCompletionSource<O> source;
      lock (mutex)
      {
        if (!Ros2cs.Ok() || disposed)
        {
          throw new InvalidOperationException("Cannot call as the class is already disposed or shutdown was called");
        }
        if (node.IsDisposed)
        {
          throw new InvalidOperationException("Cannot call as the owning node is already disposed");
        }
        long sequence_number = SendRequest(msg);
        source = new TaskCompletionSource<O>(
          options | TaskCreationOptions.RunContinuationsAsynchronously);
        return RegisterSource(source, sequence_number);
      }
    }

    /// <inheritdoc/>
    public bool Cancel(Task task)
    {
      Task<O> typedTask = task as Task<O>;
      if (typedTask == null)
      {
        return false;
      }

      lock (this.Requests)
      {
        if (!RequestSequencesByTask.TryGetValue(typedTask, out long sequenceNumber))
        {
          return false;
        }

        (TaskCompletionSource<O>, Task<O>) source = this.Requests[sequenceNumber];
        this.Requests.Remove(sequenceNumber);
        RequestSequencesByTask.Remove(typedTask);
        return source.Item1.TrySetCanceled();
      }
    }
  }
}
