// Copyright (c) 2026 Jianbin Liu.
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
using System.Collections.Generic;
using System.Security.Cryptography;
using System.Threading.Tasks;

namespace ROS2
{
  /// <summary>Matches <c>action_msgs/msg/GoalStatus</c> constants.</summary>
  public enum ActionGoalStatus : sbyte
  {
    Unknown = 0,
    Accepted = 1,
    Executing = 2,
    Canceling = 3,
    Succeeded = 4,
    Canceled = 5,
    Aborted = 6
  }

  /// <summary>Matches <c>action_msgs/srv/CancelGoal_Response</c> return codes.</summary>
  public enum ActionCancelErrorCode : sbyte
  {
    None = 0,
    Rejected = 1,
    UnknownGoalId = 2,
    GoalTerminated = 3
  }

  /// <summary>Decision returned by an action server goal callback.</summary>
  public enum ActionGoalResponse
  {
    Reject = 0,
    AcceptAndExecute = 1
  }

  /// <summary>Decision returned by an action server cancel callback.</summary>
  public enum ActionCancelResponse
  {
    Reject = 0,
    Accept = 1
  }

  /// <summary>
  /// Immutable 16-byte ROS 2 <c>unique_identifier_msgs/msg/UUID</c> in network (big-endian) byte order.
  /// Avoids the mixed-endian trap of <see cref="Guid.ToByteArray"/>.
  /// </summary>
  public readonly struct ActionUuid : IEquatable<ActionUuid>
  {
    private readonly byte[] bytes;

    private ActionUuid(byte[] rawCopy)
    {
      bytes = rawCopy;
    }

    public bool IsZero
    {
      get
      {
        if (bytes == null)
        {
          return true;
        }
        for (int i = 0; i < 16; i++)
        {
          if (bytes[i] != 0)
          {
            return false;
          }
        }
        return true;
      }
    }

    public static ActionUuid Zero { get { return new ActionUuid(new byte[16]); } }

    public static ActionUuid NewRandom()
    {
      byte[] raw = new byte[16];
      using (var rng = RandomNumberGenerator.Create())
      {
        rng.GetBytes(raw);
      }
      // RFC 4122 version 4 bits.
      raw[6] = (byte)((raw[6] & 0x0F) | 0x40);
      raw[8] = (byte)((raw[8] & 0x3F) | 0x80);
      return new ActionUuid(raw);
    }

    public static ActionUuid FromBytes(byte[] raw)
    {
      if (raw == null || raw.Length != 16)
      {
        throw new ArgumentException("Action UUID must be exactly 16 bytes.", nameof(raw));
      }
      byte[] copy = new byte[16];
      Buffer.BlockCopy(raw, 0, copy, 0, 16);
      return new ActionUuid(copy);
    }

    public static ActionUuid FromBytesAt(byte[] buffer, int offset)
    {
      if (buffer == null || offset < 0 || buffer.Length - offset < 16)
      {
        throw new ArgumentException("Buffer does not contain 16 bytes at the requested offset.");
      }
      byte[] copy = new byte[16];
      Buffer.BlockCopy(buffer, offset, copy, 0, 16);
      return new ActionUuid(copy);
    }

    public static ActionUuid FromGuid(Guid guid)
    {
      byte[] g = guid.ToByteArray();
      byte[] raw = new byte[16];
      // Convert .NET little-endian Guid fields to RFC 4122 big-endian byte order.
      raw[0] = g[3]; raw[1] = g[2]; raw[2] = g[1]; raw[3] = g[0];
      raw[4] = g[5]; raw[5] = g[4];
      raw[6] = g[7]; raw[7] = g[6];
      Buffer.BlockCopy(g, 8, raw, 8, 8);
      return new ActionUuid(raw);
    }

    public Guid ToGuid()
    {
      byte[] raw = ToBytes();
      byte[] g = new byte[16];
      g[0] = raw[3]; g[1] = raw[2]; g[2] = raw[1]; g[3] = raw[0];
      g[4] = raw[5]; g[5] = raw[4];
      g[6] = raw[7]; g[7] = raw[6];
      Buffer.BlockCopy(raw, 8, g, 8, 8);
      return new Guid(g);
    }

    public byte[] ToBytes()
    {
      byte[] copy = new byte[16];
      if (bytes != null)
      {
        Buffer.BlockCopy(bytes, 0, copy, 0, 16);
      }
      return copy;
    }

    public string ToHexString()
    {
      byte[] raw = bytes;
      if (raw == null)
      {
        return "00000000000000000000000000000000";
      }
      char[] chars = new char[32];
      const string hex = "0123456789abcdef";
      for (int i = 0; i < 16; i++)
      {
        chars[i * 2] = hex[raw[i] >> 4];
        chars[(i * 2) + 1] = hex[raw[i] & 0x0F];
      }
      return new string(chars);
    }

    public bool Equals(ActionUuid other)
    {
      byte[] a = bytes;
      byte[] b = other.bytes;
      for (int i = 0; i < 16; i++)
      {
        byte ba = a == null ? (byte)0 : a[i];
        byte bb = b == null ? (byte)0 : b[i];
        if (ba != bb)
        {
          return false;
        }
      }
      return true;
    }

    public override bool Equals(object obj) => obj is ActionUuid other && Equals(other);

    public override int GetHashCode()
    {
      unchecked
      {
        int hash = 17;
        for (int i = 0; i < 16; i++)
        {
          byte b = bytes == null ? (byte)0 : bytes[i];
          hash = (hash * 31) + b;
        }
        return hash;
      }
    }

    public override string ToString() => ToHexString();
    public static bool operator ==(ActionUuid left, ActionUuid right) => left.Equals(right);
    public static bool operator !=(ActionUuid left, ActionUuid right) => !left.Equals(right);
  }

  /// <summary>Result of a CancelGoal request.</summary>
  public sealed class ActionCancelResult
  {
    public ActionCancelResult(ActionCancelErrorCode returnCode, IReadOnlyList<ActionUuid> goalsCanceling)
    {
      ReturnCode = returnCode;
      GoalsCanceling = goalsCanceling ?? Array.Empty<ActionUuid>();
    }

    public ActionCancelErrorCode ReturnCode { get; }
    public IReadOnlyList<ActionUuid> GoalsCanceling { get; }
  }

  /// <summary>Result payload returned when a ROS 2 action goal terminates.</summary>
  public sealed class ActionResultResponse<TResult> where TResult : Message, new()
  {
    public ActionResultResponse(ActionGoalStatus status, TResult result)
    {
      Status = status;
      Result = result;
    }

    public ActionGoalStatus Status { get; }
    public TResult Result { get; }
  }

  /// <summary>Common non-generic base for action clients and servers.</summary>
  public interface IActionBase : IExtendedDisposable
  {
    string ActionName { get; }
    object Mutex { get; }
  }

  /// <summary>Internal non-generic wait-set and spin contract for action clients.</summary>
  public interface IActionClientBase : IActionBase
  {
    rcl_action_client_t Handle { get; }
    bool IsActionServerAvailable();
    bool WaitForActionServer(TimeSpan timeout);
  }

  /// <summary>Internal non-generic wait-set and spin contract for action servers.</summary>
  public interface IActionServerBase : IActionBase
  {
    rcl_action_server_t Handle { get; }
  }

  internal interface IActionClientSpinTarget : IActionClientBase
  {
    bool HasPendingTerminalDrain { get; }
    bool TryGetWaitSetCounts(out ActionWaitSetCounts counts);
    void ProcessReadyEvents(ActionClientReadyState ready);
    void TakePendingEvents();
  }

  internal interface IActionServerSpinTarget : IActionServerBase
  {
    bool TryGetWaitSetCounts(out ActionWaitSetCounts counts);
    void ProcessReadyEvents(ActionServerReadyState ready);
    void TakePendingEvents();
  }

  /// <summary>Optional interface implemented by <see cref="Node"/> to avoid breaking existing <see cref="INode"/> stubs.</summary>
  public interface IActionNode : INode
  {
    ActionClient<TAction, TGoal, TResult, TFeedback> CreateActionClient<TAction, TGoal, TResult, TFeedback>(
      string actionName,
      QualityOfServiceProfile goalServiceQos = null,
      QualityOfServiceProfile resultServiceQos = null,
      QualityOfServiceProfile cancelServiceQos = null,
      QualityOfServiceProfile feedbackTopicQos = null,
      QualityOfServiceProfile statusTopicQos = null)
      where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
      where TGoal : Message, new()
      where TResult : Message, new()
      where TFeedback : Message, new();

    /// <summary>
    /// Creates a node-owned action server with a synchronous execute callback.
    /// </summary>
    /// <remarks>
    /// If <paramref name="executeCallback"/> returns while the goal is still active, the server
    /// logs a warning and aborts the goal automatically. When work is dispatched to another thread
    /// (for example the Unity main thread), use the <see cref="Task"/>-returning overload and wait
    /// until the goal reaches a terminal state before the returned task completes.
    /// </remarks>
    ActionServer<TAction, TGoal, TResult, TFeedback> CreateActionServer<TAction, TGoal, TResult, TFeedback>(
      string actionName,
      Func<ActionUuid, TGoal, ActionGoalResponse> goalCallback,
      Action<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>> executeCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, ActionCancelResponse> cancelCallback = null,
      TimeSpan? resultTimeout = null,
      QualityOfServiceProfile goalServiceQos = null,
      QualityOfServiceProfile resultServiceQos = null,
      QualityOfServiceProfile cancelServiceQos = null,
      QualityOfServiceProfile feedbackTopicQos = null,
      QualityOfServiceProfile statusTopicQos = null)
      where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
      where TGoal : Message, new()
      where TResult : Message, new()
      where TFeedback : Message, new();

    /// <summary>
    /// Creates a node-owned action server with an asynchronous execute callback.
    /// </summary>
    /// <remarks>
    /// The server awaits the returned <see cref="Task"/> so post-<c>await</c> exceptions abort the
    /// goal instead of escaping as <c>async void</c>. If the returned task completes while the goal
    /// is still active, the server logs a warning and aborts the goal automatically.
    /// </remarks>
    ActionServer<TAction, TGoal, TResult, TFeedback> CreateActionServer<TAction, TGoal, TResult, TFeedback>(
      string actionName,
      Func<ActionUuid, TGoal, ActionGoalResponse> goalCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, Task> executeCallback,
      Func<ServerGoalHandle<TAction, TGoal, TResult, TFeedback>, ActionCancelResponse> cancelCallback = null,
      TimeSpan? resultTimeout = null,
      QualityOfServiceProfile goalServiceQos = null,
      QualityOfServiceProfile resultServiceQos = null,
      QualityOfServiceProfile cancelServiceQos = null,
      QualityOfServiceProfile feedbackTopicQos = null,
      QualityOfServiceProfile statusTopicQos = null)
      where TAction : IActionDefinition<TGoal, TResult, TFeedback>, new()
      where TGoal : Message, new()
      where TResult : Message, new()
      where TFeedback : Message, new();

    bool RemoveActionClient(IActionClientBase actionClient);
    bool RemoveActionServer(IActionServerBase actionServer);
  }
}
