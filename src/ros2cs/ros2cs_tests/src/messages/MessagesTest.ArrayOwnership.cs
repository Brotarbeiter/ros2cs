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
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class MessagesTest
    {
        private sealed class DerivedBasicTypes : test_msgs.msg.BasicTypes
        {
        }

        private static test_msgs.msg.Arrays NewPopulatedArrays(int a, int b, int c)
        {
            return new test_msgs.msg.Arrays
            {
                Basic_types_values = new[]
                {
                    new test_msgs.msg.BasicTypes { Int32_value = a },
                    new test_msgs.msg.BasicTypes { Int32_value = b },
                    new test_msgs.msg.BasicTypes { Int32_value = c }
                },
                Constants_values = new[]
                {
                    new test_msgs.msg.Constants(),
                    new test_msgs.msg.Constants(),
                    new test_msgs.msg.Constants()
                },
                Defaults_values = new[]
                {
                    new test_msgs.msg.Defaults { Int32_value = a + 10 },
                    new test_msgs.msg.Defaults { Int32_value = b + 10 },
                    new test_msgs.msg.Defaults { Int32_value = c + 10 }
                }
            };
        }

        [Test]
        public void FixedArrayElementMovedToAnotherFieldIsNotDisposedPrematurely()
        {
            using var writer = new test_msgs.msg.MultiNested();
            for (int i = 0; i < writer.Array_of_arrays.Length; i++)
            {
                writer.Array_of_arrays[i] = NewPopulatedArrays(i, i + 1, i + 2);
                writer.Array_of_bounded_sequences[i] = new test_msgs.msg.BoundedSequences();
                writer.Array_of_unbounded_sequences[i] = new test_msgs.msg.UnboundedSequences();
            }
            using var seqSeed = NewPopulatedArrays(100, 101, 102);
            writer.Unbounded_sequence_of_arrays = new[] { seqSeed };
            writer.WriteNativeMessage();
            ROS2.Internal.MessageInternals writerInternals = writer;

            using var reader = new test_msgs.msg.MultiNested();
            reader.Array_of_arrays = null;
            reader.ReadNativeMessage(writerInternals.Handle);
            var moved = reader.Array_of_arrays[0];
            Assert.That(moved.IsDisposed, Is.False);

            // Move the read-owned element into a different field of matching length before re-reading.
            reader.Array_of_arrays = null;
            reader.Unbounded_sequence_of_arrays = new[] { moved };
            reader.ReadNativeMessage(writerInternals.Handle);
            Assert.That(moved.IsDisposed, Is.False);

            // Once no field references the moved element, re-reading must dispose it.
            reader.Unbounded_sequence_of_arrays = Array.Empty<test_msgs.msg.Arrays>();
            reader.ReadNativeMessage(writerInternals.Handle);
            Assert.That(moved.IsDisposed, Is.True);
        }

        [Test]
        public void DynamicSequenceShrinkDoesNotDisposeElementReferencedByFixedArray()
        {
            using var writer = new test_msgs.msg.MultiNested();
            for (int i = 0; i < writer.Array_of_arrays.Length; i++)
            {
                writer.Array_of_arrays[i] = NewPopulatedArrays(i, i + 1, i + 2);
                writer.Array_of_bounded_sequences[i] = new test_msgs.msg.BoundedSequences();
                writer.Array_of_unbounded_sequences[i] = new test_msgs.msg.UnboundedSequences();
            }
            using var seqSeed = NewPopulatedArrays(200, 201, 202);
            writer.Unbounded_sequence_of_arrays = new[] { seqSeed };
            writer.WriteNativeMessage();

            using var reader = new test_msgs.msg.MultiNested();
            reader.ReadNativeMessage(((ROS2.Internal.MessageInternals)writer).Handle);
            var shared = reader.Unbounded_sequence_of_arrays[0];
            Assert.That(shared.IsDisposed, Is.False);

            // Hold the sequence-owned element in a fixed array slot, then shrink the sequence to length 0.
            reader.Array_of_arrays[0] = shared;
            writer.Unbounded_sequence_of_arrays = Array.Empty<test_msgs.msg.Arrays>();
            writer.WriteNativeMessage();
            reader.ReadNativeMessage(((ROS2.Internal.MessageInternals)writer).Handle);
            Assert.That(shared.IsDisposed, Is.False);

            // Once the fixed array also drops the moved sequence-owned element, the next read must dispose it immediately.
            reader.Array_of_arrays[0] = new test_msgs.msg.Arrays();
            reader.ReadNativeMessage(((ROS2.Internal.MessageInternals)writer).Handle);
            Assert.That(shared.IsDisposed, Is.True);
        }

        [Test]
        public void CovariantDerivedFixedArrayIsNormalizedWithoutArrayTypeMismatch()
        {
            using var writer = NewPopulatedArrays(11, 22, 33);
            writer.WriteNativeMessage();
            ROS2.Internal.MessageInternals writerInternals = writer;

            using var callerOwned = new DerivedBasicTypes();
            using var reader = new test_msgs.msg.Arrays();
            reader.Basic_types_values = new DerivedBasicTypes[] { callerOwned, null, null };
            reader.ReadNativeMessage(writerInternals.Handle);

            Assert.That(reader.Basic_types_values.GetType(), Is.EqualTo(typeof(test_msgs.msg.BasicTypes[])));
            Assert.That(ReferenceEquals(reader.Basic_types_values[0], callerOwned), Is.True);
            Assert.That(callerOwned.IsDisposed, Is.False);
            Assert.That(reader.Basic_types_values[0].Int32_value, Is.EqualTo(11));
            Assert.That(reader.Basic_types_values[1].Int32_value, Is.EqualTo(22));
            Assert.That(reader.Basic_types_values[2].Int32_value, Is.EqualTo(33));
        }

        [Test]
        public void ServiceRequestFixedArrayHandlesOwnershipAndCovariance()
        {
            using var writer = new test_msgs.srv.Arrays_Request
            {
                Basic_types_values = new[]
                {
                    new test_msgs.msg.BasicTypes { Int32_value = 7 },
                    new test_msgs.msg.BasicTypes { Int32_value = 8 },
                    new test_msgs.msg.BasicTypes { Int32_value = 9 }
                },
                Constants_values = new[]
                {
                    new test_msgs.msg.Constants(),
                    new test_msgs.msg.Constants(),
                    new test_msgs.msg.Constants()
                },
                Defaults_values = new[]
                {
                    new test_msgs.msg.Defaults { Int32_value = 17 },
                    new test_msgs.msg.Defaults { Int32_value = 18 },
                    new test_msgs.msg.Defaults { Int32_value = 19 }
                }
            };
            writer.WriteNativeMessage();
            ROS2.Internal.MessageInternals writerInternals = writer;

            using var reader = new test_msgs.srv.Arrays_Request();
            reader.Basic_types_values = null;
            reader.ReadNativeMessage(writerInternals.Handle);
            var previousFirst = reader.Basic_types_values[0];
            Assert.That(previousFirst.IsDisposed, Is.False);

            using var callerOwned = new DerivedBasicTypes();
            reader.Basic_types_values = new DerivedBasicTypes[] { callerOwned, null, null };
            reader.ReadNativeMessage(writerInternals.Handle);
            Assert.That(previousFirst.IsDisposed, Is.True);
            Assert.That(callerOwned.IsDisposed, Is.False);
            Assert.That(reader.Basic_types_values.GetType(), Is.EqualTo(typeof(test_msgs.msg.BasicTypes[])));
            Assert.That(reader.Basic_types_values[0].Int32_value, Is.EqualTo(7));
            Assert.That(reader.Basic_types_values[1].Int32_value, Is.EqualTo(8));
            Assert.That(reader.Basic_types_values[2].Int32_value, Is.EqualTo(9));
        }
    }
}
