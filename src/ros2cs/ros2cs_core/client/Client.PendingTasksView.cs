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
// - Split PendingTasksView nested helper out of Client.cs into client/Client.PendingTasksView.cs.

using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;

namespace ROS2
{
  public partial class Client<I, O>
  {
    /// <summary>
    /// Wrapper to avoid exposing <see cref="TaskCompletionSource{TResult}"/> to users.
    /// </summary>
    /// <remarks>
    /// The locking used is required because the user may access the view while <see cref="TakeMessage"/> is running.
    /// </remarks>
    private class PendingTasksView : IReadOnlyDictionary<long, Task<O>>, IReadOnlyDictionary<long, Task>
    {
      public Task<O> this[long key]
      {
        get
        {
          lock (this.Requests)
          {
            return this.Requests[key].Item2;
          }
        }
      }

      Task IReadOnlyDictionary<long, Task>.this[long key]
      {
        get { return this[key]; }
      }

      public IEnumerable<long> Keys
      {
        get
        {
          lock (this.Requests)
          {
            return this.Requests.Keys.ToArray();
          }
        }
      }

      public IEnumerable<Task<O>> Values
      {
        get
        {
          lock (this.Requests)
          {
            return this.Requests.Values.Select(value => value.Item2).ToArray();
          }
        }
      }

      IEnumerable<Task> IReadOnlyDictionary<long, Task>.Values
      {
        get { return this.Values; }
      }

      public int Count
      {
        get
        {
          lock (this.Requests)
          {
            return this.Requests.Count;
          }
        }
      }

      private readonly IReadOnlyDictionary<long, (TaskCompletionSource<O>, Task<O>)> Requests;

      public PendingTasksView(IReadOnlyDictionary<long, (TaskCompletionSource<O>, Task<O>)> requests)
      {
        this.Requests = requests;
      }

      public bool ContainsKey(long key)
      {
        lock (this.Requests)
        {
          return this.Requests.ContainsKey(key);
        }
      }

      public bool TryGetValue(long key, out Task<O> value)
      {
        bool success = false;
        (TaskCompletionSource<O>, Task<O>) source = default((TaskCompletionSource<O>, Task<O>));
        lock (this.Requests)
        {
          success = this.Requests.TryGetValue(key, out source);
        }
        value = source.Item2;
        return success;
      }

      bool IReadOnlyDictionary<long, Task>.TryGetValue(long key, out Task value)
      {
        bool success = this.TryGetValue(key, out var task);
        value = task;
        return success;
      }

      public IEnumerator<KeyValuePair<long, Task<O>>> GetEnumerator()
      {
        lock (this.Requests)
        {
          return this.Requests
            .Select(pair => new KeyValuePair<long, Task<O>>(pair.Key, pair.Value.Item2))
            .ToArray()
            .AsEnumerable()
            .GetEnumerator();
        }
      }

      IEnumerator IEnumerable.GetEnumerator()
      {
        return this.GetEnumerator();
      }

      IEnumerator<KeyValuePair<long, Task>> IEnumerable<KeyValuePair<long, Task>>.GetEnumerator()
      {
        lock (this.Requests)
        {
          return this.Requests
            .Select(pair => new KeyValuePair<long, Task>(pair.Key, pair.Value.Item2))
            .ToArray()
            .AsEnumerable()
            .GetEnumerator();
        }
      }
    }
  }
}
