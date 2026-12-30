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
// - Added a child-process probe for generated message finalizer safety.

using System;
using System.Runtime.CompilerServices;

namespace ROS2.Test
{
    /// <summary>
    /// Standalone process used by CTest to prove leaked generated messages do not crash during finalizer processing.
    /// </summary>
    internal static class GeneratedMessageFinalizerProbe
    {
        /// <summary>Create leaked generated messages before and across Ros2cs shutdown, then force finalizers.</summary>
        public static int Main(string[] args)
        {
            try
            {
                CreatePreInitLeakedMessages();
                ForceFinalizerSweep();

                // Hold references past Ros2cs.Shutdown() so collection/finalization runs strictly post-shutdown.
                CreatePostShutdownLeakedMessages();
                ForceFinalizerSweep();
                Console.WriteLine("GENERATED_MESSAGE_FINALIZER_PROBE_PASS");
                return 0;
            }
            catch (Exception e)
            {
                Console.Error.WriteLine(e);
                return 1;
            }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static void CreatePreInitLeakedMessages()
        {
            CreateGeneratedString();
            CreateGeneratedDirectNested();
            CreateGeneratedNestedSequence();
            CreateGeneratedServiceRequest();
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static void CreatePostShutdownLeakedMessages()
        {
            Ros2cs.Init();
            object[] leakedMessages = null;
            try
            {
                leakedMessages = new object[]
                {
                    CreateGeneratedString(),
                    CreateGeneratedDirectNested(),
                    CreateGeneratedNestedSequence(),
                    CreateGeneratedServiceRequest(),
                };
            }
            finally
            {
                if (Ros2cs.Ok())
                {
                    Ros2cs.Shutdown();
                }
                // Keep all messages rooted until Ros2cs.Shutdown() has completed so they cannot be
                // finalized before shutdown finishes.
                GC.KeepAlive(leakedMessages);
            }
        }

        /// <summary>Create a generated string message with an allocated native handle.</summary>
        private static std_msgs.msg.String CreateGeneratedString()
        {
            std_msgs.msg.String msg = new std_msgs.msg.String();
            msg.Data = "generated_message_finalizer_probe";
            msg.WriteNativeMessage();
            return msg;
        }

        /// <summary>Create a generated message with a direct nested member.</summary>
        private static test_msgs.msg.Nested CreateGeneratedDirectNested()
        {
            test_msgs.msg.Nested msg = new test_msgs.msg.Nested();
            msg.Basic_types_value.Int32_value = 42;
            msg.WriteNativeMessage();
            return msg;
        }

        /// <summary>Create a generated message with a nested sequence member.</summary>
        private static test_msgs.msg.UnboundedSequences CreateGeneratedNestedSequence()
        {
            test_msgs.msg.UnboundedSequences msg = new test_msgs.msg.UnboundedSequences();
            msg.Basic_types_values = new[] { new test_msgs.msg.BasicTypes() };
            msg.Basic_types_values[0].Int32_value = 42;
            msg.WriteNativeMessage();
            return msg;
        }

        /// <summary>Create a generated service request message.</summary>
        private static test_msgs.srv.BasicTypes_Request CreateGeneratedServiceRequest()
        {
            test_msgs.srv.BasicTypes_Request msg = new test_msgs.srv.BasicTypes_Request();
            msg.Int32_value = 42;
            msg.WriteNativeMessage();
            return msg;
        }

        /// <summary>Force finalizers in this child process so native crashes do not kill the NUnit runner.</summary>
        private static void ForceFinalizerSweep()
        {
            // Three passes are a conservative runtime heuristic: one Collect may not flush every finalizable object.
            for (int i = 0; i < 3; ++i)
            {
                GC.Collect();
                GC.WaitForPendingFinalizers();
            }
        }
    }
}
