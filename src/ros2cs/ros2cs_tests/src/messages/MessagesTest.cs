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
// - Added native roundtrip coverage for int8 sequences.
// - Added generated message finalizer policy coverage.
// - Expanded finalizer policy coverage across loaded generated message types.
// - Split MessagesTest into partial files under src/messages/.

using System;
using System.IO;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using ros2cs_abi_test_interfaces.msg;
using ros2cs_abi_test_interfaces.srv;

namespace ROS2.Test
{
    [TestFixture]
    public partial class MessagesTest
    {
        [Test]
        public void GeneratedMessagePreservesInteropWidths()
        {
            using var writer = new WidthProbe();
            using var reader = new WidthProbe();

            int revision = 0;
            foreach (int length in new[] { 0, 4, 4, 1, 0, 2 })
            {
                writer.Scalar_char = '\u00ff';
                writer.Char_array[0] = '\0';
                writer.Char_array[1] = 'Z';
                writer.Char_array[2] = '\u0080';
                writer.Char_sequence = Enumerable.Range(0, length)
                    .Select(index => (char)(128 + revision + index)).ToArray();
                writer.Scalar_long_double = Math.PI;
                writer.Long_double_array[0] = double.Epsilon;
                writer.Long_double_array[1] = -1e200;
                writer.Long_double_sequence = Enumerable.Range(0, length)
                    .Select(index => Math.PI * (revision + index + 1)).ToArray();
                writer.Bounded_long_double = writer.Long_double_sequence;

                writer.WriteNativeMessage();
                reader.ReadNativeMessage(writer.Handle);

                Assert.That(reader.Scalar_char, Is.EqualTo(writer.Scalar_char));
                Assert.That(reader.Char_array, Is.EqualTo(writer.Char_array));
                Assert.That(reader.Char_sequence, Is.EqualTo(writer.Char_sequence));
                Assert.That(reader.Scalar_long_double, Is.EqualTo(writer.Scalar_long_double));
                Assert.That(reader.Long_double_array, Is.EqualTo(writer.Long_double_array));
                Assert.That(reader.Long_double_sequence, Is.EqualTo(writer.Long_double_sequence));
                Assert.That(reader.Bounded_long_double, Is.EqualTo(writer.Bounded_long_double));
                revision++;
            }
        }

        [Test]
        public void GeneratedServicePreservesInteropWidths()
        {
            using var request = new WidthService_Request();
            using var receivedRequest = new WidthService_Request();
            using var response = new WidthService_Response();
            using var receivedResponse = new WidthService_Response();

            double[][] samples = {
                Array.Empty<double>(), new[] { Math.PI, -1e200 }, new[] { 0.125, double.Epsilon },
                new[] { -0.25 }, Array.Empty<double>()
            };
            foreach (double[] values in samples)
            {
                request.Scalar_char = '\u00ff';
                request.Char_array[1] = '\u0080';
                request.Char_array[2] = 'Q';
                request.Values = values;
                request.Bounded_values = values;
                request.WriteNativeMessage();
                receivedRequest.ReadNativeMessage(request.Handle);

                Assert.That(receivedRequest.Scalar_char, Is.EqualTo(request.Scalar_char));
                Assert.That(receivedRequest.Char_array, Is.EqualTo(request.Char_array));
                Assert.That(receivedRequest.Values, Is.EqualTo(values));
                Assert.That(receivedRequest.Bounded_values, Is.EqualTo(values));

                response.Total = values.Sum();
                response.Totals[0] = double.Epsilon;
                response.Totals[1] = -1e200;
                response.Chars = values.Select(value => value < 0 ? '\u00ff' : '\u0080').ToArray();
                response.WriteNativeMessage();
                receivedResponse.ReadNativeMessage(response.Handle);

                Assert.That(receivedResponse.Total, Is.EqualTo(response.Total));
                Assert.That(receivedResponse.Totals, Is.EqualTo(response.Totals));
                Assert.That(receivedResponse.Chars, Is.EqualTo(response.Chars));
            }
        }

        /// <summary>Verifies a generated message starts undisposed and can be used with deterministic disposal.</summary>
        [Test]
        public void CreateMessage()
        {
            using var msg = new std_msgs.msg.Bool();
            Assert.That(msg.IsDisposed, Is.False);
        }

        /// <summary>Verifies a generated bool property round-trips managed values without native writes.</summary>
        [Test]
        public void SetBoolData()
        {
            using var msg = new std_msgs.msg.Bool();
            Assert.That(msg.Data, Is.False);
            msg.Data = true;
            Assert.That(msg.Data, Is.True);
            msg.Data = false;
            Assert.That(msg.Data, Is.False);
        }

        /// <summary>Verifies a generated int64 property round-trips managed values without native writes.</summary>
        [Test]
        public void SetInt64Data()
        {
            using var msg = new std_msgs.msg.Int64();
            Assert.That(msg.Data, Is.EqualTo(0));
            msg.Data = 12345;
            Assert.That(msg.Data, Is.EqualTo(12345));
        }

        /// <summary>Verifies a generated string property preserves assigned managed text.</summary>
        [Test]
        public void SetStringData()
        {
            using var msg = new std_msgs.msg.String();
            Assert.That(msg.Data, Is.EqualTo(""));
            msg.Data = "Show me what you got!";
            Assert.That(msg.Data, Is.EqualTo("Show me what you got!"));
        }

        /// <summary>Generated messages must not call native destroy functions from finalizers.</summary>
        [Test]
        public void GeneratedMessagesDoNotDeclareFinalizer()
        {
            LoadGeneratedMessageAssemblies();

            var messageTypes = AppDomain.CurrentDomain.GetAssemblies()
                .SelectMany(assembly =>
                {
                    try
                    {
                        return assembly.GetTypes();
                    }
                    catch (ReflectionTypeLoadException e)
                    {
                        return e.Types.Where(type => type != null);
                    }
                })
                .Where(type => type != null)
                .Where(type => typeof(Message).IsAssignableFrom(type))
                .Where(type => !type.IsAbstract)
                .ToArray();

            Assert.That(messageTypes, Is.Not.Empty);

            foreach (Type messageType in messageTypes)
            {
                var finalizeMethod = messageType.GetMethod(
                    "Finalize",
                    BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.DeclaredOnly);

                Assert.That(finalizeMethod, Is.Null, messageType.FullName + " declares a finalizer.");
            }
        }

        private static void LoadGeneratedMessageAssemblies()
        {
            string outputDirectory = AppContext.BaseDirectory;
            // rosidl_generator_cs emits one managed assembly per package with the *_assembly.dll suffix.
            string[] assemblyPaths = Directory.GetFiles(outputDirectory, "*_assembly.dll");
            Assert.That(assemblyPaths, Is.Not.Empty);

            foreach (string assemblyPath in assemblyPaths)
            {
                Assembly.LoadFrom(assemblyPath);
            }
        }

        /// <summary>Verifies generated messages expose IDL default values and allow overriding them.</summary>
        [Test]
        public void SetDefaults()
        {
            using var msg = new test_msgs.msg.Defaults();
            msg.Int32_value = 24;
            Assert.That(msg.Int32_value, Is.EqualTo(24));
            msg.Float32_value = 3.14F;
            Assert.That(msg.Float32_value, Is.EqualTo(3.14F));
        }

        /// <summary>Verifies generated string fields accept regular managed string assignment.</summary>
        [Test]
        public void SetStrings()
        {
            using var msg = new test_msgs.msg.Strings();
            msg.String_value = "Turtles all the way down";
            Assert.That(msg.String_value, Is.EqualTo("Turtles all the way down"));
        }

        /// <summary>Verifies generated unbounded sequence properties preserve representative managed arrays.</summary>
        [Test]
        public void SetUnboundedSequences()
        {
            using var msg = new test_msgs.msg.UnboundedSequences();
            bool[] setBoolSequence = new bool[2];
            setBoolSequence[0] = true;
            setBoolSequence[1] = false;
            msg.Bool_values = setBoolSequence;

            bool[] getBoolSequence = msg.Bool_values;
            Assert.That(getBoolSequence.Length, Is.EqualTo(2));
            Assert.That(getBoolSequence[0], Is.True);
            Assert.That(getBoolSequence[1], Is.False);

            int[] setIntSequence = new int[2];
            setIntSequence[0] = 123;
            setIntSequence[1] = 456;
            using var msg2 = new test_msgs.msg.UnboundedSequences();
            msg2.Int32_values = setIntSequence;
            int[] getIntList = msg2.Int32_values;
            Assert.That(getIntList.Length, Is.EqualTo(2));
            Assert.That(getIntList[0], Is.EqualTo(123));
            Assert.That(getIntList[1], Is.EqualTo(456));

            string[] setStringSequence = new string[2];
            setStringSequence[0] = "Hello";
            setStringSequence[1] = "world";
            using var msg3 = new test_msgs.msg.UnboundedSequences();
            msg3.String_values = setStringSequence;
            string[] getStringSequence = msg3.String_values;
            Assert.That(getStringSequence.Length, Is.EqualTo(2));
            Assert.That(getStringSequence[0], Is.EqualTo("Hello"));
            Assert.That(getStringSequence[1], Is.EqualTo("world"));
        }

        /// <summary>Verifies generated int8 sequence marshaling preserves signed values through native storage.</summary>
        [Test]
        public void NativeRoundtripPreservesInt8Sequence()
        {
            sbyte[] expected = new sbyte[] { -128, -1, 0, 1, 127 };
            using var msg = new test_msgs.msg.UnboundedSequences();
            msg.Int8_values = expected;

            msg.WriteNativeMessage();
            msg.Int8_values = new sbyte[0];
            msg.ReadNativeMessage();

            Assert.That(msg.Int8_values, Is.EqualTo(expected));
        }

        /// <summary>Verifies generated primitive sequence marshaling preserves representative native layouts.</summary>
        [Test]
        public void NativeRoundtripPreservesRepresentativeSequences()
        {
            bool[] expectedBool = new bool[] { true, false, true };
            double[] expectedFloat64 = new double[] { -1.5, 0.0, 42.25 };
            string[] expectedString = new string[] { "hello", "", "世界" };
            using var msg = new test_msgs.msg.UnboundedSequences();
            msg.Bool_values = expectedBool;
            msg.Float64_values = expectedFloat64;
            msg.String_values = expectedString;

            msg.WriteNativeMessage();
            msg.Bool_values = Array.Empty<bool>();
            msg.Float64_values = Array.Empty<double>();
            msg.String_values = Array.Empty<string>();
            msg.ReadNativeMessage();

            Assert.That(msg.Bool_values, Is.EqualTo(expectedBool));
            Assert.That(msg.Float64_values, Is.EqualTo(expectedFloat64));
            Assert.That(msg.String_values, Is.EqualTo(expectedString));
        }
    }
}
