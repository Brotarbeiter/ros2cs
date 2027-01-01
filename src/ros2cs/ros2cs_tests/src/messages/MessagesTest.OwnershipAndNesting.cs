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
// - Split fixed-array, ownership, nesting and mid-sequence failure tests from MessagesTest.cs.

using System;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class MessagesTest
    {
        /// <summary>Verifies generated fixed-size array marshaling preserves primitive, string, and nested values.</summary>
        [Test]
        public void NativeRoundtripPreservesFixedSizeArrays()
        {
            bool[] expectedBool = new bool[] { true, false, true };
            int[] expectedInt32 = new int[] { -7, 0, 42 };
            string[] expectedString = new string[] { "fixed", "", "数组" };
            int[] expectedNestedInt32 = new int[] { 11, 22, 33 };
            byte[] expectedConstants = new byte[] { 1, 2, 3 };
            int[] expectedDefaultsInt32 = new int[] { 101, 202, 303 };

            using var msg = new test_msgs.msg.Arrays();
            for (int i = 0; i < msg.Bool_values.Length; i++)
            {
                msg.Bool_values[i] = expectedBool[i];
                msg.Int32_values[i] = expectedInt32[i];
                msg.String_values[i] = expectedString[i];
                msg.String_values_default[i] = "default-" + i;
                msg.Basic_types_values[i] = new test_msgs.msg.BasicTypes
                {
                    Int32_value = expectedNestedInt32[i]
                };
                msg.Constants_values[i] = new test_msgs.msg.Constants
                {
                    Structure_needs_at_least_one_member = expectedConstants[i]
                };
                msg.Defaults_values[i] = new test_msgs.msg.Defaults
                {
                    Int32_value = expectedDefaultsInt32[i]
                };
            }

            msg.WriteNativeMessage();
            Array.Clear(msg.Bool_values, 0, msg.Bool_values.Length);
            Array.Clear(msg.Int32_values, 0, msg.Int32_values.Length);
            for (int i = 0; i < msg.String_values.Length; i++)
            {
                msg.String_values[i] = "";
                msg.Basic_types_values[i].Int32_value = -1;
                msg.Constants_values[i].Structure_needs_at_least_one_member = 0;
                msg.Defaults_values[i].Int32_value = -1;
            }

            msg.ReadNativeMessage();

            Assert.That(msg.Bool_values, Is.EqualTo(expectedBool));
            Assert.That(msg.Int32_values, Is.EqualTo(expectedInt32));
            Assert.That(msg.String_values, Is.EqualTo(expectedString));
            for (int i = 0; i < expectedNestedInt32.Length; i++)
            {
                Assert.That(msg.Basic_types_values[i].Int32_value, Is.EqualTo(expectedNestedInt32[i]));
                Assert.That(
                    msg.Constants_values[i].Structure_needs_at_least_one_member,
                    Is.EqualTo(expectedConstants[i]));
                Assert.That(msg.Defaults_values[i].Int32_value, Is.EqualTo(expectedDefaultsInt32[i]));
            }
        }

        /// <summary>Fresh generated messages must not allocate native storage just to read from it.</summary>
        [Test]
        public void ReadNativeMessageWithoutNativeHandleThrows()
        {
            using var msg = new std_msgs.msg.Empty();

            Assert.Throws<InvalidOperationException>(() => msg.ReadNativeMessage());
        }

        /// <summary>Handle-taking native read/write overloads must respect Dispose state before using a handle.</summary>
        [Test]
        public void NativeMessageOverloadsThrowAfterDispose()
        {
            var msg = new std_msgs.msg.Empty();

            msg.Dispose();

            Assert.Throws<ObjectDisposedException>(() => msg.ReadNativeMessage(IntPtr.Zero));
            Assert.Throws<ObjectDisposedException>(() => msg.WriteNativeMessage(IntPtr.Zero));
        }

        /// <summary>Generated type support access must respect Dispose state like handle access does.</summary>
        [Test]
        public void TypeSupportHandleThrowsAfterDispose()
        {
            var msg = new std_msgs.msg.Empty();
            ROS2.Internal.MessageInternals internals = msg;

            msg.Dispose();

            Assert.Throws<ObjectDisposedException>(() => { _ = internals.TypeSupportHandle; });
        }

        /// <summary>Generated parent messages own direct nested message members created by their constructor.</summary>
        [Test]
        public void DisposeReleasesDirectNestedMessages()
        {
            var msg = new test_msgs.msg.Nested();
            test_msgs.msg.BasicTypes nested = msg.Basic_types_value;
            _ = nested.Handle;

            msg.Dispose();

            Assert.That(msg.IsDisposed, Is.True);
            Assert.That(nested.IsDisposed, Is.True);
        }

        /// <summary>Direct nested members remain parent-owned after reading from native storage.</summary>
        [Test]
        public void DisposeReleasesDirectNestedMessagesAfterNativeRead()
        {
            var msg = new test_msgs.msg.Nested();
            test_msgs.msg.BasicTypes nested = msg.Basic_types_value;
            msg.Basic_types_value.Int32_value = 42;

            msg.WriteNativeMessage();
            msg.ReadNativeMessage();
            msg.Dispose();

            Assert.That(nested.IsDisposed, Is.True);
        }

        /// <summary>Nested sequence elements are caller-owned and must not be disposed by the parent message.</summary>
        [Test]
        public void DisposeDoesNotReleaseNestedSequenceElements()
        {
            using var nested = new test_msgs.msg.BasicTypes();
            var msg = new test_msgs.msg.UnboundedSequences
            {
                Basic_types_values = new[] { nested }
            };

            msg.Dispose();

            Assert.That(nested.IsDisposed, Is.False);
        }

        /// <summary>Sequence elements materialized by ReadNativeMessage are parent-owned, unlike caller-supplied elements.</summary>
        [Test]
        public void DisposeReleasesReadOwnedNestedSequenceElements()
        {
            using var callerOwnedNested = new test_msgs.msg.BasicTypes();
            var msg = new test_msgs.msg.UnboundedSequences
            {
                Basic_types_values = new[] { callerOwnedNested }
            };
            callerOwnedNested.Int32_value = 42;

            msg.WriteNativeMessage();
            msg.Basic_types_values = Array.Empty<test_msgs.msg.BasicTypes>();
            msg.ReadNativeMessage();
            test_msgs.msg.BasicTypes readOwnedNested = msg.Basic_types_values[0];

            msg.Dispose();

            Assert.That(callerOwnedNested.IsDisposed, Is.False);
            Assert.That(readOwnedNested.IsDisposed, Is.True);
        }

        /// <summary>Verifies generated bounded sequence properties preserve representative managed arrays.</summary>
        [Test]
        public void SetBoundedSequences()
        {
            using var msg = new test_msgs.msg.BoundedSequences();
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
            using var msg2 = new test_msgs.msg.BoundedSequences();
            msg2.Int32_values = setIntSequence;
            int[] getIntList = msg2.Int32_values;
            Assert.That(getIntList.Length, Is.EqualTo(2));
            Assert.That(getIntList[0], Is.EqualTo(123));
            Assert.That(getIntList[1], Is.EqualTo(456));

            string[] setStringSequence = new string[2];
            setStringSequence[0] = "Hello";
            setStringSequence[1] = "world";
            using var msg3 = new test_msgs.msg.BoundedSequences();
            msg3.String_values = setStringSequence;
            string[] getStringSequence = msg3.String_values;
            Assert.That(getStringSequence.Length, Is.EqualTo(2));
            Assert.That(getStringSequence[0], Is.EqualTo("Hello"));
            Assert.That(getStringSequence[1], Is.EqualTo("world"));
        }

        /// <summary>Verifies direct nested message properties return a stable managed wrapper.</summary>
        [Test]
        public void SetNested()
        {
            using var msg = new test_msgs.msg.Nested();
            test_msgs.msg.BasicTypes basic_types_msg = msg.Basic_types_value;
            Assert.That(basic_types_msg.Int32_value, Is.EqualTo(0));
            basic_types_msg.Int32_value = 25;
            Assert.That(basic_types_msg.Int32_value, Is.EqualTo(25));
            test_msgs.msg.BasicTypes basic_types_msg2 = msg.Basic_types_value;
            Assert.That(basic_types_msg2.Int32_value, Is.EqualTo(25));
        }

        /// <summary>Verifies nested sequence properties preserve nested generated messages and their string arrays.</summary>
        [Test]
        public void SetMultiNested()
        {
            using var msg = new test_msgs.msg.MultiNested();

            msg.Unbounded_sequence_of_unbounded_sequences = new test_msgs.msg.UnboundedSequences[3];
            using var setUnboundedSequences = new test_msgs.msg.UnboundedSequences();
            string[] string_array = new string[2];
            setUnboundedSequences.String_values = string_array;
            setUnboundedSequences.String_values[0] = "hello";

            msg.Unbounded_sequence_of_unbounded_sequences[0] = setUnboundedSequences;
            msg.Unbounded_sequence_of_unbounded_sequences[0].String_values[1] = "world";

            Assert.That(msg.Unbounded_sequence_of_unbounded_sequences.Length, Is.EqualTo(3));

            var getUnboundedOfUnbounded = msg.Unbounded_sequence_of_unbounded_sequences;

            Assert.That(getUnboundedOfUnbounded[0].String_values[0], Is.EqualTo("hello"));
            Assert.That(getUnboundedOfUnbounded[0].String_values[1], Is.EqualTo("world"));
        }

        /// <summary>A write failure partway through a sequence must leave the message disposable and reusable.</summary>
        [Test]
        public void MidSequenceWriteFailureAllowsSafeDisposeAndRewrite()
        {
            using (var element0 = new test_msgs.msg.BasicTypes { Int32_value = 7 })
            using (var disposedAfterFailure = new test_msgs.msg.UnboundedSequences())
            {
                disposedAfterFailure.Basic_types_values = new[] { element0, null };
                Assert.That(
                    Assert.Throws<InvalidOperationException>(() => disposedAfterFailure.WriteNativeMessage()).Message,
                    Does.Contain("basic_types_values[1]").And.Contain("null"));
            }

            using var firstElement = new test_msgs.msg.BasicTypes { Int32_value = 11 };
            using var validFirst = new test_msgs.msg.BasicTypes { Int32_value = 19 };
            using var validSecond = new test_msgs.msg.BasicTypes { Int32_value = 23 };
            using var reused = new test_msgs.msg.UnboundedSequences();

            reused.Basic_types_values = new[] { firstElement, null };
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => reused.WriteNativeMessage()).Message,
                Does.Contain("basic_types_values[1]").And.Contain("null"));

            reused.Basic_types_values = new[] { validFirst, validSecond };
            reused.String_values = new[] { "first", null };
            Assert.Throws<InvalidOperationException>(() => reused.WriteNativeMessage());

            reused.String_values = new[] { "first", "second" };
            Assert.DoesNotThrow(() => reused.WriteNativeMessage());

            reused.Basic_types_values = Array.Empty<test_msgs.msg.BasicTypes>();
            reused.String_values = Array.Empty<string>();
            reused.ReadNativeMessage();

            Assert.That(reused.Basic_types_values.Length, Is.EqualTo(2));
            Assert.That(reused.Basic_types_values[0].Int32_value, Is.EqualTo(19));
            Assert.That(reused.Basic_types_values[1].Int32_value, Is.EqualTo(23));
            Assert.That(reused.String_values, Is.EqualTo(new[] { "first", "second" }));
        }

        /// <summary>Fixed-size arrays support direct assignment while rejecting null or wrong-length writes.</summary>
        [Test]
        public void FixedSizeArraySettersValidateNullAndLengthOnWriteAndReallocateOnRead()
        {
            using var msg = new test_msgs.msg.Arrays();
            msg.Bool_values = new[] { true, false, true };
            msg.Int32_values = new[] { 10, 20, 30 };
            msg.String_values = new[] { "a", "b", "c" };
            msg.String_values_default = new[] { "d0", "d1", "d2" };
            msg.Basic_types_values = new[]
            {
                new test_msgs.msg.BasicTypes { Int32_value = 1 },
                new test_msgs.msg.BasicTypes { Int32_value = 2 },
                new test_msgs.msg.BasicTypes { Int32_value = 3 }
            };
            msg.Constants_values = new[]
            {
                new test_msgs.msg.Constants(),
                new test_msgs.msg.Constants(),
                new test_msgs.msg.Constants()
            };
            msg.Defaults_values = new[]
            {
                new test_msgs.msg.Defaults { Int32_value = 4 },
                new test_msgs.msg.Defaults { Int32_value = 5 },
                new test_msgs.msg.Defaults { Int32_value = 6 }
            };

            Assert.DoesNotThrow(() => msg.WriteNativeMessage());

            msg.Int32_values = null;
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("int32_values").And.Contain("null"));
            msg.Int32_values = new[] { 1, 2 };
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("int32_values").And.Contain("3"));

            msg.Int32_values = new[] { 10, 20, 30 };
            msg.String_values = null;
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("string_values").And.Contain("null"));
            msg.String_values = new[] { "only-one" };
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("string_values").And.Contain("3"));

            // Reading after replacing with wrong-length arrays must reallocate to IDL fixed size.
            msg.Int32_values = new[] { 99 };
            msg.String_values = new[] { "x", "y" };
            msg.ReadNativeMessage();
            Assert.That(msg.Int32_values, Is.EqualTo(new[] { 10, 20, 30 }));
            Assert.That(msg.String_values, Is.EqualTo(new[] { "a", "b", "c" }));
        }

        /// <summary>Assigning null to a sequence property fails explicitly on write.</summary>
        [Test]
        public void NullSequencePropertyFailsExplicitlyOnWrite()
        {
            using var msg = new test_msgs.msg.UnboundedSequences();
            msg.Int32_values = null;
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("int32_values").And.Contain("null"));

            msg.Int32_values = Array.Empty<int>();
            msg.String_values = null;
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("string_values").And.Contain("null"));
        }

        /// <summary>Replacing a nested fixed-size array must dispose old read-owned elements without touching caller-owned ones.</summary>
        [Test]
        public void NestedFixedArrayReplacementDisposesOnlyReadOwnedElements()
        {
            using var writer = new test_msgs.msg.Arrays();
            writer.Basic_types_values = new[]
            {
                new test_msgs.msg.BasicTypes { Int32_value = 1 },
                new test_msgs.msg.BasicTypes { Int32_value = 2 },
                new test_msgs.msg.BasicTypes { Int32_value = 3 }
            };
            writer.Constants_values = new[]
            {
                new test_msgs.msg.Constants(),
                new test_msgs.msg.Constants(),
                new test_msgs.msg.Constants()
            };
            writer.Defaults_values = new[]
            {
                new test_msgs.msg.Defaults { Int32_value = 4 },
                new test_msgs.msg.Defaults { Int32_value = 5 },
                new test_msgs.msg.Defaults { Int32_value = 6 }
            };
            writer.WriteNativeMessage();

            using var caller0 = new test_msgs.msg.BasicTypes();
            using var caller1 = new test_msgs.msg.BasicTypes();
            using var caller2 = new test_msgs.msg.BasicTypes();
            test_msgs.msg.BasicTypes[] firstRead;
            test_msgs.msg.BasicTypes[] secondRead;
            test_msgs.msg.BasicTypes[] thirdRead;

            using (var reader = new test_msgs.msg.Arrays())
            {
                reader.ReadNativeMessage(writer.Handle);
                firstRead = reader.Basic_types_values;
                Assert.That(firstRead[0].IsDisposed, Is.False);

                // Null replacement + re-read must dispose all prior read-owned elements immediately.
                reader.Basic_types_values = null;
                reader.ReadNativeMessage(writer.Handle);
                secondRead = reader.Basic_types_values;
                foreach (var element in firstRead)
                {
                    Assert.That(element.IsDisposed, Is.True);
                }
                Assert.That(secondRead[0].IsDisposed, Is.False);

                // Wrong-length replacement containing one old owned element must dispose all prior owned elements.
                reader.Basic_types_values = new[] { secondRead[0] };
                reader.ReadNativeMessage(writer.Handle);
                thirdRead = reader.Basic_types_values;
                foreach (var element in secondRead)
                {
                    Assert.That(element.IsDisposed, Is.True);
                }

                // Keep one owned element alongside two caller-owned elements: owned slot stays alive,
                // replaced owned slots dispose immediately, caller-owned elements stay untouched.
                reader.Basic_types_values = new[] { thirdRead[0], caller1, caller2 };
                reader.ReadNativeMessage(writer.Handle);
                Assert.That(thirdRead[0].IsDisposed, Is.False);
                Assert.That(thirdRead[1].IsDisposed, Is.True);
                Assert.That(thirdRead[2].IsDisposed, Is.True);
                Assert.That(caller1.IsDisposed, Is.False);
                Assert.That(caller2.IsDisposed, Is.False);

                // In-place slot overwrite must also dispose the displaced owned element immediately.
                reader.Basic_types_values[0] = caller0;
                reader.ReadNativeMessage(writer.Handle);
                Assert.That(thirdRead[0].IsDisposed, Is.True);
                Assert.That(caller0.IsDisposed, Is.False);
                Assert.That(caller1.IsDisposed, Is.False);
                Assert.That(caller2.IsDisposed, Is.False);
            }

            Assert.That(caller0.IsDisposed, Is.False);
            Assert.That(caller1.IsDisposed, Is.False);
            Assert.That(caller2.IsDisposed, Is.False);
        }

        /// <summary>Null nested elements in fixed-size arrays fail with field and index on both msg and srv.</summary>
        [Test]
        public void NullNestedElementInFixedArrayReportsFieldName()
        {
            using var msg = new test_msgs.msg.Arrays();
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage()).Message,
                Does.Contain("basic_types_values[0]").And.Contain("null"));

            using var req = new test_msgs.srv.Arrays_Request();
            req.Basic_types_values = new test_msgs.msg.BasicTypes[3];
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => req.WriteNativeMessage()).Message,
                Does.Contain("basic_types_values[0]").And.Contain("null"));
            req.Basic_types_values = new[]
            {
                new test_msgs.msg.BasicTypes { Int32_value = 1 },
                null,
                new test_msgs.msg.BasicTypes { Int32_value = 3 }
            };
            Assert.That(
                Assert.Throws<InvalidOperationException>(() => req.WriteNativeMessage()).Message,
                Does.Contain("basic_types_values[1]").And.Contain("null"));
        }
    }
}
