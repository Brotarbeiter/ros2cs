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
// - Added disposed client availability coverage.
// - Split service availability, disposal, pending-request and cancellation tests from ClientTest.cs.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;
using example_interfaces.srv;
using ROS2.Internal;

namespace ROS2.Test
{
    public partial class ClientTest
    {
        [Test]
        public void ClientWaitForService()
        {
            Assert.That(Client.IsServiceAvailable(), Is.False);
            {
                using var service = Node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                    SERVICE_NAME,
                    HandleRequest
                );
                SpinUntil(
                    () => Client.IsServiceAvailable(),
                    "Timed out waiting for service to become available.");
            }
            SpinUntil(
                () => !Client.IsServiceAvailable(),
                "Timed out waiting for service to become unavailable.",
                ServiceDisappearanceTimeout);
        }

        [Test]
        public void ClientTryWaitForService()
        {
            Assert.That(Client.TryWaitForService(TimeSpan.FromMilliseconds(100)), Is.False);

            using var service = Node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                SERVICE_NAME,
                HandleRequest
            );

            Assert.That(Client.TryWaitForService(SpinTimeout), Is.True);
        }

        [Test]
        public void ClientTryWaitForServiceSupportsMaximumTimeout()
        {
            using var service = Node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                SERVICE_NAME,
                HandleRequest
            );

            Assert.That(Client.TryWaitForService(TimeSpan.MaxValue), Is.True);
        }

        [Test]
        public void ClientWaitForServiceAfterDisposeReturnsFalse()
        {
            Client.Dispose();

            Assert.That(Client.IsServiceAvailable(), Is.False);
        }

        [Test]
        public void DisposedClientHandling()
        {
            Assert.That(Client.IsDisposed, Is.False);
            Client.Dispose();
            Assert.That(Client.IsDisposed);
            Assert.DoesNotThrow(() => { Ros2cs.SpinOnce(Node, 0.1); });
        }

        [Test]
        public void DisposedClientTasks()
        {
            Ros2cs.SpinOnce(Node, 0.1);
            using var service = Node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                SERVICE_NAME,
                HandleRequest
            );
            var task = Client.CallAsync(CreateRequest(42, 3));
            Client.Dispose();

            Assert.That(Client.IsDisposed);
            Assert.Throws<AggregateException>(task.Wait);
            Assert.That(task.IsFaulted);
            Assert.That(task.Exception.InnerExceptions.Any(e => e is ObjectDisposedException));
            Assert.DoesNotThrow(() => { Ros2cs.SpinOnce(Node, 0.1); });
        }

        [Test]
        public void DisposedClientRunsPendingContinuationsOutsideDispose()
        {
            Task pendingTask = Client.CallAsync(CreateRequest(42, 3));
            using var continuationStarted = new ManualResetEventSlim(false);
            int disposeThreadId = Environment.CurrentManagedThreadId;
            int continuationThreadId = 0;
            bool continuationObservedDisposedTask = false;
            Task continuation = pendingTask.ContinueWith(
                completedTask =>
                {
                    continuationThreadId = Environment.CurrentManagedThreadId;
                    continuationObservedDisposedTask = completedTask.IsFaulted &&
                        completedTask.Exception.InnerExceptions.Any(
                            exception => exception is ObjectDisposedException);
                    using var continuationNode =
                        Ros2cs.CreateNode("client_dispose_continuation_node");
                    continuationStarted.Set();
                },
                CancellationToken.None,
                TaskContinuationOptions.ExecuteSynchronously,
                TaskScheduler.Default);

            Client.Dispose();

            Assert.That(continuation.Wait(TimeSpan.FromSeconds(5)), Is.True);
            Assert.That(continuationStarted.IsSet, Is.True);
            Assert.That(continuationThreadId, Is.Not.EqualTo(disposeThreadId));
            Assert.That(continuationObservedDisposedTask, Is.True);
            Assert.That(pendingTask.IsFaulted, Is.True);
            Assert.That(
                pendingTask.Exception.InnerExceptions.Any(
                    exception => exception is ObjectDisposedException),
                Is.True);
        }

        [Test]
        public void DisposingClientCompletesPendingTasksWhenScratchMessageDisposeFails()
        {
            Task<AddTwoInts_Response> pendingTask = Client.CallAsync(CreateRequest(42, 3));
            var throwingMessage = new ThrowingResponseMessage();
            FieldInfo scratchField = typeof(Client<AddTwoInts_Request, AddTwoInts_Response>)
                .GetField("responseScratchMessage", BindingFlags.Instance | BindingFlags.NonPublic);
            scratchField.SetValue(Client, throwingMessage);

            InvalidOperationException exception = Assert.Throws<InvalidOperationException>(
                () => Client.Dispose());

            Assert.That(exception.Message, Is.EqualTo("response scratch disposal failed"));
            Assert.That(Client.IsDisposed, Is.True);
            Assert.That(Client.PendingRequests.Count, Is.Zero);
            Assert.That(pendingTask.IsFaulted, Is.True);
            Assert.That(
                pendingTask.Exception.InnerExceptions.Any(
                    error => error is ObjectDisposedException),
                Is.True);

            Assert.DoesNotThrow(() => Client.Dispose());
            Assert.That(throwingMessage.DisposeCalls, Is.EqualTo(1));
        }

        [Test]
        public void ReinitializeDisposedClient()
        {
            Client.Dispose();
            Client = Node.CreateClient<AddTwoInts_Request, AddTwoInts_Response>(SERVICE_NAME);
            Assert.DoesNotThrow(() => { Ros2cs.SpinOnce(Node, 0.1); });
        }

        [Test]
        public void ClientPendingRequests()
        {
            using var service = Node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                SERVICE_NAME,
                HandleRequest
            );
            Task[] tasks = Enumerable
                .Range(0, 3)
                .Select(i => this.CreateRequest(i, 100 - i))
                .Select(request => this.Client.CallAsync(request))
                .ToArray();

            Assert.That(this.Client.PendingRequests.Count, Is.EqualTo(3));

            SpinUntil(() => tasks.Any(task => task.IsCompleted), "Timed out waiting for any pending request to complete.");

            int completed = tasks.Where(task => task.IsCompletedSuccessfully).Count();

            Assert.That(completed, Is.GreaterThan(0));
            Assert.That(this.Client.PendingRequests.Count, Is.EqualTo(tasks.Length - completed));
        }

        [Test]
        public void ClientPendingRequestsCast()
        {
            IReadOnlyDictionary<long, Task> requests = (this.Client as IClientBase).PendingRequests;
            Task pendingTask = this.Client.CallAsync(this.CreateRequest(3, 4));

            Assert.That(requests.Keys, Is.EquivalentTo(this.Client.PendingRequests.Keys));
            Assert.That(this.Client.Cancel(pendingTask), Is.True);
        }

        [Test]
        public void ClientCancel()
        {
            Assert.That(this.Client.Cancel(Task.CompletedTask), Is.False);

            using var service = Node.CreateService<AddTwoInts_Request, AddTwoInts_Response>(
                SERVICE_NAME,
                HandleRequest
            );
            Task finishedTask = this.Client.CallAsync(this.CreateRequest(3, 4));

            SpinUntil(() => finishedTask.IsCompleted, "Timed out waiting for finished request before cancel check.");

            Assert.That(this.Client.Cancel(finishedTask), Is.False);

            Task pendingTask = this.Client.CallAsync(this.CreateRequest(3, 4));

            Assert.That(this.Client.Cancel(pendingTask));
            Assert.That(pendingTask.IsCanceled);
            Assert.That(this.Client.PendingRequests.Count, Is.Zero);

            Assert.DoesNotThrow(() => { Ros2cs.SpinOnce(Node, 0.1); });
        }

        private sealed class ThrowingResponseMessage : Message, MessageInternals
        {
            private readonly bool throwOnDispose;

            public ThrowingResponseMessage(bool throwOnDispose = true)
            {
                this.throwOnDispose = throwOnDispose;
            }

            public IntPtr Handle { get { return IntPtr.Zero; } }
            public IntPtr TypeSupportHandle { get { return IntPtr.Zero; } }
            public bool IsDisposed { get; private set; }
            public int DisposeCalls { get; private set; }

            public void ReadNativeMessage()
            {
                throw new InvalidOperationException("response unmarshal failed");
            }

            public void WriteNativeMessage()
            {
            }

            public void Dispose()
            {
                DisposeCalls++;
                IsDisposed = true;
                if (throwOnDispose)
                {
                    throw new InvalidOperationException("response scratch disposal failed");
                }
            }
        }
    }
}
