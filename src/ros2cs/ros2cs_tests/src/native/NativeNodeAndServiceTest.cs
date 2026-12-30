// Copyright 2019 Dyno Robotics (by Samuel Lindgren samuel@dynorobotics.se)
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
// - Split the native Node fixture from NativeMethodsTest.cs into src/native/.

using NUnit.Framework;
using System;
using System.Threading;
using ROS2.Test;
using ROS2.Internal;
using example_interfaces.srv;

namespace ROS2.TestNativeMethods
{
    [TestFixture]
    public class Node
    {
        rcl_context_t context;
        rcl_node_t node;
        IntPtr nodeOptions = new IntPtr();

        [OneTimeSetUp]
        public void OneTimeSetUp()
        {
            RCLInitialize.InitRcl(ref context);
            NodeInitialize.InitNode(ref node, ref nodeOptions, ref context);
        }

        [OneTimeTearDown]
        public void OneTimeTearDown()
        {
            NodeInitialize.ShutdownNode(ref node, nodeOptions);
            RCLInitialize.ShutdownRcl(ref context);
        }

        [Test]
        public void NodeGetName()
        {
            string nodeNameFromRcl = Utils.PtrToString(NativeRcl.rcl_node_get_name(ref node));
            Assert.That("node_test", Is.EqualTo(nodeNameFromRcl));
        }

        [Test]
        public void NodeGetNamespace()
        {
            string nodeNamespaceFromRcl = Utils.PtrToString(NativeRcl.rcl_node_get_namespace(ref node));
            Assert.That("/ns", Is.EqualTo(nodeNamespaceFromRcl));
        }

        [Test]
        public void CountPublishersAndSubscribersOnEmptyTopic()
        {
            UIntPtr count = UIntPtr.Zero;
            TestUtils.AssertRetOk(NativeRcl.rcl_count_publishers(
                ref node,
                "/native_graph_count_empty_topic",
                ref count));
            Assert.That(count, Is.EqualTo(UIntPtr.Zero));

            TestUtils.AssertRetOk(NativeRcl.rcl_count_subscribers(
                ref node,
                "/native_graph_count_empty_topic",
                ref count));
            Assert.That(count, Is.EqualTo(UIntPtr.Zero));
        }

        [Test]
        public void GetTopicNamesAndTypesReturnsOkAndNonNull()
        {
            IntPtr result = IntPtr.Zero;
            try
            {
                TestUtils.AssertRetOk(NativeRclInterface.rclcs_get_topic_names_and_types(
                    ref node,
                    false,
                    out result));
                Assert.That(result, Is.Not.EqualTo(IntPtr.Zero));
            }
            finally
            {
                NativeRclInterface.rclcs_dispose_topic_names_and_types(result);
            }
        }

        [Test]
        public void DisposeTopicNamesAndTypesAcceptsNull()
        {
            Assert.DoesNotThrow(() => NativeRclInterface.rclcs_dispose_topic_names_and_types(IntPtr.Zero));
        }

        [Test]
        public void GetZeroInitializedClientAndService()
        {
            rcl_client_t client = NativeRcl.rcl_get_zero_initialized_client();
            rcl_service_t service = NativeRcl.rcl_get_zero_initialized_service();

            Assert.That(client, Is.EqualTo(default(rcl_client_t)));
            Assert.That(service, Is.EqualTo(default(rcl_service_t)));
        }

        [Test]
        public void ClientAndServiceCreateOptions()
        {
            using (QualityOfServiceProfile qos = new QualityOfServiceProfile(QosPresetProfile.SERVICES_DEFAULT))
            {
                IntPtr clientOptions = NativeRclInterface.rclcs_client_create_options(qos.handle);
                IntPtr serviceOptions = NativeRclInterface.rclcs_service_create_options(qos.handle);
                try
                {
                    Assert.That(clientOptions, Is.Not.EqualTo(IntPtr.Zero));
                    Assert.That(serviceOptions, Is.Not.EqualTo(IntPtr.Zero));
                }
                finally
                {
                    NativeRclInterface.rclcs_client_dispose_options(clientOptions);
                    NativeRclInterface.rclcs_service_dispose_options(serviceOptions);
                }
            }
        }

        [Test]
        public void ClientAndServiceDisposeOptionsAcceptNull()
        {
            Assert.DoesNotThrow(() => NativeRclInterface.rclcs_client_dispose_options(IntPtr.Zero));
            Assert.DoesNotThrow(() => NativeRclInterface.rclcs_service_dispose_options(IntPtr.Zero));
        }

        [Test]
        public void ServiceServerIsAvailableMarshalsBoolOutput()
        {
            rcl_client_t client = NativeRcl.rcl_get_zero_initialized_client();
            rcl_service_t service = NativeRcl.rcl_get_zero_initialized_service();
            IntPtr clientOptions = IntPtr.Zero;
            IntPtr serviceOptions = IntPtr.Zero;
            bool clientInitialized = false;
            bool serviceInitialized = false;

            using (QualityOfServiceProfile qos = new QualityOfServiceProfile(QosPresetProfile.SERVICES_DEFAULT))
            using (AddTwoInts_Request request = new AddTwoInts_Request())
            {
                MessageInternals requestInternals = request;
                IntPtr typeSupportHandle = requestInternals.TypeSupportHandle;
                clientOptions = NativeRclInterface.rclcs_client_create_options(qos.handle);
                serviceOptions = NativeRclInterface.rclcs_service_create_options(qos.handle);
                Assert.That(clientOptions, Is.Not.EqualTo(IntPtr.Zero));
                Assert.That(serviceOptions, Is.Not.EqualTo(IntPtr.Zero));
                try
                {
                    TestUtils.AssertRetOk(NativeRcl.rcl_service_init(
                        ref service,
                        ref node,
                        typeSupportHandle,
                        "native_service_available_test",
                        serviceOptions));
                    serviceInitialized = true;

                    TestUtils.AssertRetOk(NativeRcl.rcl_client_init(
                        ref client,
                        ref node,
                        typeSupportHandle,
                        "native_service_available_test",
                        clientOptions));
                    clientInitialized = true;

                    bool isAvailable = false;
                    DateTime deadline = DateTime.UtcNow.AddSeconds(2);
                    do
                    {
                        TestUtils.AssertRetOk(NativeRcl.rcl_service_server_is_available(
                            ref node,
                            ref client,
                            ref isAvailable));
                        if (isAvailable)
                        {
                            break;
                        }
                        Thread.Sleep(10);
                    } while (DateTime.UtcNow < deadline);

                    Assert.That(isAvailable, Is.True);
                }
                finally
                {
                    if (clientInitialized)
                    {
                        TestUtils.AssertRetOk(NativeRcl.rcl_client_fini(ref client, ref node));
                    }
                    if (serviceInitialized)
                    {
                        TestUtils.AssertRetOk(NativeRcl.rcl_service_fini(ref service, ref node));
                    }
                    if (clientOptions != IntPtr.Zero)
                    {
                        NativeRclInterface.rclcs_client_dispose_options(clientOptions);
                    }
                    if (serviceOptions != IntPtr.Zero)
                    {
                        NativeRclInterface.rclcs_service_dispose_options(serviceOptions);
                    }
                }
            }
        }

        [Test]
        public void ClientServiceRequestResponseNativeRoundtrip()
        {
            rcl_client_t client = NativeRcl.rcl_get_zero_initialized_client();
            rcl_service_t service = NativeRcl.rcl_get_zero_initialized_service();
            IntPtr clientOptions = IntPtr.Zero;
            IntPtr serviceOptions = IntPtr.Zero;
            bool clientInitialized = false;
            bool serviceInitialized = false;

            using (QualityOfServiceProfile qos = new QualityOfServiceProfile(QosPresetProfile.SERVICES_DEFAULT))
            using (AddTwoInts_Request request = new AddTwoInts_Request { A = 4, B = 5 })
            using (AddTwoInts_Request takenRequest = new AddTwoInts_Request())
            using (AddTwoInts_Response response = new AddTwoInts_Response())
            using (AddTwoInts_Response takenResponse = new AddTwoInts_Response())
            {
                MessageInternals requestInternals = request;
                IntPtr typeSupportHandle = requestInternals.TypeSupportHandle;
                clientOptions = NativeRclInterface.rclcs_client_create_options(qos.handle);
                serviceOptions = NativeRclInterface.rclcs_service_create_options(qos.handle);
                Assert.That(clientOptions, Is.Not.EqualTo(IntPtr.Zero));
                Assert.That(serviceOptions, Is.Not.EqualTo(IntPtr.Zero));
                try
                {
                    TestUtils.AssertRetOk(NativeRcl.rcl_service_init(
                        ref service,
                        ref node,
                        typeSupportHandle,
                        "native_client_service_roundtrip_test",
                        serviceOptions));
                    serviceInitialized = true;

                    TestUtils.AssertRetOk(NativeRcl.rcl_client_init(
                        ref client,
                        ref node,
                        typeSupportHandle,
                        "native_client_service_roundtrip_test",
                        clientOptions));
                    clientInitialized = true;

                    AssertClientAndServiceCanBeAddedToWaitSet(ref client, ref service);
                    AssertServiceAvailable(ref client);

                    long sequenceNumber = 0;
                    request.WriteNativeMessage();
                    TestUtils.AssertRetOk(NativeRcl.rcl_send_request(
                        ref client,
                        requestInternals.Handle,
                        ref sequenceNumber));

                    rcl_rmw_request_id_t requestHeader = default(rcl_rmw_request_id_t);
                    MessageInternals takenRequestInternals = takenRequest;
                    AssertEventuallyReturns(
                        () => NativeRcl.rcl_take_request(
                            ref service,
                            ref requestHeader,
                            takenRequestInternals.Handle),
                        RCLReturnEnum.RCL_RET_SERVICE_TAKE_FAILED);
                    takenRequest.ReadNativeMessage();
                    Assert.That(takenRequest.A, Is.EqualTo(4));
                    Assert.That(takenRequest.B, Is.EqualTo(5));

                    response.Sum = takenRequest.A + takenRequest.B;
                    MessageInternals responseInternals = response;
                    response.WriteNativeMessage();
                    TestUtils.AssertRetOk(NativeRcl.rcl_send_response(
                        ref service,
                        ref requestHeader,
                        responseInternals.Handle));

                    rcl_rmw_request_id_t responseHeader = default(rcl_rmw_request_id_t);
                    MessageInternals takenResponseInternals = takenResponse;
                    AssertEventuallyReturns(
                        () => NativeRcl.rcl_take_response(
                            ref client,
                            ref responseHeader,
                            takenResponseInternals.Handle),
                        RCLReturnEnum.RCL_RET_CLIENT_TAKE_FAILED);
                    Assert.That(responseHeader.sequence_number, Is.EqualTo(sequenceNumber));
                    takenResponse.ReadNativeMessage();
                    Assert.That(takenResponse.Sum, Is.EqualTo(9));
                }
                finally
                {
                    if (clientInitialized)
                    {
                        TestUtils.AssertRetOk(NativeRcl.rcl_client_fini(ref client, ref node));
                    }
                    if (serviceInitialized)
                    {
                        TestUtils.AssertRetOk(NativeRcl.rcl_service_fini(ref service, ref node));
                    }
                    if (clientOptions != IntPtr.Zero)
                    {
                        NativeRclInterface.rclcs_client_dispose_options(clientOptions);
                    }
                    if (serviceOptions != IntPtr.Zero)
                    {
                        NativeRclInterface.rclcs_service_dispose_options(serviceOptions);
                    }
                }
            }
        }

        private static void AssertEventuallyReturns(Func<int> nativeCall, RCLReturnEnum retryCode)
        {
            DateTime deadline = DateTime.UtcNow.AddSeconds(2);
            RCLReturnEnum ret;
            do
            {
                ret = (RCLReturnEnum)nativeCall();
                if (ret == RCLReturnEnum.RCL_RET_OK)
                {
                    return;
                }
                if (ret != retryCode)
                {
                    Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
                }
                Thread.Sleep(10);
            } while (DateTime.UtcNow < deadline);

            Assert.That(ret, Is.EqualTo(RCLReturnEnum.RCL_RET_OK), Utils.PopRclErrorString());
        }

        private void AssertServiceAvailable(ref rcl_client_t client)
        {
            bool isAvailable = false;
            DateTime deadline = DateTime.UtcNow.AddSeconds(2);
            do
            {
                TestUtils.AssertRetOk(NativeRcl.rcl_service_server_is_available(
                    ref node,
                    ref client,
                    ref isAvailable));
                if (isAvailable)
                {
                    return;
                }
                Thread.Sleep(10);
            } while (DateTime.UtcNow < deadline);

            Assert.That(isAvailable, Is.True);
        }

        private void AssertClientAndServiceCanBeAddedToWaitSet(
            ref rcl_client_t client,
            ref rcl_service_t service)
        {
            rcl_allocator_t allocator = NativeRcl.rcutils_get_default_allocator();
            rcl_wait_set_t waitSet = NativeRcl.rcl_get_zero_initialized_wait_set();
            bool waitSetInitialized = false;
            try
            {
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_init(
                    ref waitSet,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)0,
                    (UIntPtr)1,
                    (UIntPtr)1,
                    (UIntPtr)0,
                    ref context,
                    allocator));
                waitSetInitialized = true;
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_clear(ref waitSet));

                UIntPtr clientIndex = (UIntPtr)42;
                UIntPtr serviceIndex = (UIntPtr)42;
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_add_client(ref waitSet, ref client, ref clientIndex));
                TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_add_service(ref waitSet, ref service, ref serviceIndex));
                Assert.That(clientIndex.ToUInt64(), Is.EqualTo(0));
                Assert.That(serviceIndex.ToUInt64(), Is.EqualTo(0));
            }
            finally
            {
                if (waitSetInitialized)
                {
                    TestUtils.AssertRetOk(NativeRcl.rcl_wait_set_fini(ref waitSet));
                }
            }
        }
    }
}
