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
// - Added UTF-8 native string encoding and null string field coverage.
// - Added embedded NUL and unpaired surrogate rejection coverage.
// - Split string and wstring marshaling tests from MessagesTest.cs.

using System;
using System.Runtime.InteropServices;
using System.Text;
using NUnit.Framework;

namespace ROS2.Test
{
    public partial class MessagesTest
    {
        // Contains Latin-1, CJK and a non-BMP character, so no legacy ANSI code page can represent all of it.
        internal const string NonAsciiText = "äöü 中文 \U0001F680";

        [DllImport("rosidl_runtime_c", CallingConvention = CallingConvention.Cdecl)]
        [return: MarshalAs(UnmanagedType.I1)]
        private static extern bool rosidl_runtime_c__String__assign(IntPtr str, byte[] value);

        // rosidl_runtime_c__String layout: char *data; size_t size; size_t capacity.
        private static byte[] ReadNativeStringBytes(IntPtr nativeString)
        {
            IntPtr data = Marshal.ReadIntPtr(nativeString);
            long size = Marshal.ReadIntPtr(nativeString, IntPtr.Size).ToInt64();
            byte[] bytes = new byte[size];
            if (size > 0)
            {
                Marshal.Copy(data, bytes, 0, (int)size);
            }
            return bytes;
        }

        private static byte[] NulTerminatedUtf8(string value)
        {
            byte[] encoded = Encoding.UTF8.GetBytes(value);
            byte[] terminated = new byte[encoded.Length + 1];
            Array.Copy(encoded, terminated, encoded.Length);
            return terminated;
        }

        /// <summary>Verifies generated wstring fields preserve Unicode through native storage.</summary>
        [Test]
        public void NativeRoundtripPreservesWStrings()
        {
            using var msg = new test_msgs.msg.WStrings();
            msg.Wstring_value = "Hello 世界";
            msg.Wstring_value_default1 = "Bonjour";
            msg.Wstring_value_default2 = "Hellö wörld!";
            msg.Wstring_value_default3 = "ハローワールド";

            msg.WriteNativeMessage();
            msg.Wstring_value = "";
            msg.Wstring_value_default1 = "";
            msg.Wstring_value_default2 = "";
            msg.Wstring_value_default3 = "";
            msg.ReadNativeMessage();

            Assert.That(msg.Wstring_value, Is.EqualTo("Hello 世界"));
            Assert.That(msg.Wstring_value_default1, Is.EqualTo("Bonjour"));
            Assert.That(msg.Wstring_value_default2, Is.EqualTo("Hellö wörld!"));
            Assert.That(msg.Wstring_value_default3, Is.EqualTo("ハローワールド"));
        }

        /// <summary>ROS 2 strings are UTF-8 on the wire; native storage must hold UTF-8 bytes on every runtime.</summary>
        [Test]
        public void NativeStringWriteStoresUtf8Bytes()
        {
            using var msg = new std_msgs.msg.String();
            msg.Data = NonAsciiText;

            msg.WriteNativeMessage();

            // std_msgs__msg__String starts with its rosidl_runtime_c__String data member.
            Assert.That(ReadNativeStringBytes(msg.Handle), Is.EqualTo(Encoding.UTF8.GetBytes(NonAsciiText)));
        }

        /// <summary>UTF-8 bytes written by native code must decode to the same managed text.</summary>
        [Test]
        public void NativeStringReadDecodesUtf8Bytes()
        {
            using var msg = new std_msgs.msg.String();
            Assert.That(rosidl_runtime_c__String__assign(msg.Handle, NulTerminatedUtf8(NonAsciiText)), Is.True);

            msg.ReadNativeMessage();

            Assert.That(msg.Data, Is.EqualTo(NonAsciiText));
        }

        /// <summary>Scalar, fixed-array and sequence string fields must round-trip non-ASCII text.</summary>
        [Test]
        public void NativeRoundtripPreservesNonAsciiStringFields()
        {
            using var strings = new test_msgs.msg.Strings();
            using var sequences = new test_msgs.msg.UnboundedSequences();
            using var arrays = new test_msgs.msg.Arrays();
            strings.String_value = NonAsciiText;
            sequences.String_values = new[] { NonAsciiText, "", "ascii" };
            // Fixed arrays of nested messages start with null elements; fill them so the write reaches the strings.
            for (int i = 0; i < arrays.String_values.Length; i++)
            {
                arrays.Basic_types_values[i] = new test_msgs.msg.BasicTypes();
                arrays.Constants_values[i] = new test_msgs.msg.Constants();
                arrays.Defaults_values[i] = new test_msgs.msg.Defaults();
            }
            arrays.String_values[0] = NonAsciiText;

            strings.WriteNativeMessage();
            sequences.WriteNativeMessage();
            arrays.WriteNativeMessage();
            strings.String_value = "";
            sequences.String_values = Array.Empty<string>();
            arrays.String_values[0] = "";
            strings.ReadNativeMessage();
            sequences.ReadNativeMessage();
            arrays.ReadNativeMessage();

            Assert.That(strings.String_value, Is.EqualTo(NonAsciiText));
            Assert.That(sequences.String_values, Is.EqualTo(new[] { NonAsciiText, "", "ascii" }));
            Assert.That(arrays.String_values, Is.EqualTo(new[] { NonAsciiText, "", "" }),
                "untouched fixed-array string elements are written as empty strings");
        }

        /// <summary>Embedded NUL would truncate a NUL-terminated ROS 2 string, so writes reject it.</summary>
        [Test]
        public void NativeWriteRejectsEmbeddedNul()
        {
            using var narrow = new std_msgs.msg.String();
            using var sequences = new test_msgs.msg.UnboundedSequences();
            using var wide = new test_msgs.msg.WStrings();
            narrow.Data = "ABC\0DEF";
            sequences.String_values = new[] { "ok", "A\0B" };
            wide.Wstring_value = "W\0X";

            var narrowError = Assert.Throws<InvalidOperationException>(() => narrow.WriteNativeMessage());
            var sequenceError = Assert.Throws<InvalidOperationException>(() => sequences.WriteNativeMessage());
            var wideError = Assert.Throws<InvalidOperationException>(() => wide.WriteNativeMessage());

            Assert.That(narrowError.Message, Does.Contain("data").And.Contain("NUL"));
            Assert.That(sequenceError.Message, Does.Contain("string_values[1]"));
            Assert.That(wideError.Message, Does.Contain("wstring_value"));
        }

        /// <summary>Text that is not valid UTF-16 cannot be encoded as UTF-8 and must not be replaced silently.</summary>
        [Test]
        public void NativeWriteRejectsUnpairedSurrogate()
        {
            using var msg = new std_msgs.msg.String();
            msg.Data = "bad \uD800 surrogate";

            var exception = Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage());

            Assert.That(exception.Message, Does.Contain("data"));
        }

        /// <summary>A null scalar string must fail the write instead of leaving the previous native value in place.</summary>
        [Test]
        public void NativeWriteRejectsNullScalarString()
        {
            using var msg = new std_msgs.msg.String();
            msg.Data = "previous";
            msg.WriteNativeMessage();
            msg.Data = null;

            var exception = Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage());

            Assert.That(exception.Message, Does.Contain("data"));
        }

        /// <summary>A null sequence or array string element must fail the write and name the field.</summary>
        [Test]
        public void NativeWriteRejectsNullStringElements()
        {
            using var sequences = new test_msgs.msg.UnboundedSequences();
            using var arrays = new test_msgs.msg.Arrays();
            sequences.String_values = new[] { "first", null };
            arrays.String_values[1] = null;

            var sequenceException = Assert.Throws<InvalidOperationException>(() => sequences.WriteNativeMessage());
            var arrayException = Assert.Throws<InvalidOperationException>(() => arrays.WriteNativeMessage());

            Assert.That(sequenceException.Message, Does.Contain("string_values"));
            Assert.That(arrayException.Message, Does.Contain("string_values"));
        }

        /// <summary>A null wide string must fail the write like a null narrow string.</summary>
        [Test]
        public void NativeWriteRejectsNullWString()
        {
            using var msg = new test_msgs.msg.WStrings();
            msg.Wstring_value = null;

            var exception = Assert.Throws<InvalidOperationException>(() => msg.WriteNativeMessage());

            Assert.That(exception.Message, Does.Contain("wstring_value"));
        }

        /// <summary>WString arrays and bounded/unbounded sequences survive 3->0->1->3 reuse and surrogate pairs.</summary>
        [Test]
        public void NativeRoundtripReusesWStringArraysAndSequencesWithEmoji()
        {
            using var msg = new test_msgs.msg.WStrings();
            string[] fixedValues = { "äöü 中文 \U0001F680", "", "日本語" };
            string[][] sequenceSteps =
            {
                new[] { "first \U0001F680", "第二", "troisième" },
                Array.Empty<string>(),
                new[] { "solo \U0001F389" },
                new[] { "a", "b \U0001F600", "c 世界" }
            };

            msg.Wstring_value = NonAsciiText;
            msg.Array_of_wstrings = fixedValues;
            foreach (string[] step in sequenceSteps)
            {
                msg.Bounded_sequence_of_wstrings = step;
                msg.Unbounded_sequence_of_wstrings = step;
                msg.WriteNativeMessage();

                msg.Wstring_value = "";
                msg.Array_of_wstrings = new[] { "", "", "" };
                msg.Bounded_sequence_of_wstrings = new[] { "stale" };
                msg.Unbounded_sequence_of_wstrings = new[] { "stale", "extra" };
                msg.ReadNativeMessage();

                Assert.That(msg.Wstring_value, Is.EqualTo(NonAsciiText));
                Assert.That(msg.Array_of_wstrings, Is.EqualTo(fixedValues));
                Assert.That(msg.Bounded_sequence_of_wstrings, Is.EqualTo(step));
                Assert.That(msg.Unbounded_sequence_of_wstrings, Is.EqualTo(step));
            }
        }
    }
}
