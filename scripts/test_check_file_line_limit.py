#!/usr/bin/env python3
# Copyright (c) 2026 Jianbin Liu.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Unit tests for scripts/check_file_line_limit.py."""

from __future__ import annotations

import io
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_file_line_limit as checker  # noqa: E402


def _init_git_repo(root: Path, files: dict[str, bytes]) -> None:
    subprocess.run(["git", "init", "-q"], cwd=root, check=True, capture_output=True)
    for rel, content in files.items():
        target = root / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)
    if files:
        subprocess.run(["git", "add", "."], cwd=root, check=True, capture_output=True)


def _lines(count: int, newline: bytes = b"\n", trailing_newline: bool = True) -> bytes:
    body = newline.join(f"// line {i}".encode("ascii") for i in range(count))
    return body + newline if trailing_newline and count > 0 else body


class CheckFileLineLimitTest(unittest.TestCase):
    def test_exact_limit_passes_and_exempt_formats_are_ignored(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _init_git_repo(
                root,
                {
                    "src/Ok.cs": _lines(500, b"\n"),
                    "src/OkCrlf.py": _lines(500, b"\r\n", trailing_newline=False),
                    "templates/msg.c.em": _lines(650),
                    "CMakeLists.txt": _lines(620),
                    "cmake/helper.cmake": _lines(610),
                    ".github/workflows/ci.yml": _lines(550),
                    "README.md": _lines(700),
                },
            )
            stdout = io.StringIO()
            stderr = io.StringIO()
            with redirect_stdout(stdout), redirect_stderr(stderr):
                code = checker.main(["--repo-root", str(root), "--max-lines", "500"])
            self.assertEqual(code, 0, stderr.getvalue())
            self.assertIn("checked 2 code/script files", stdout.getvalue())
            self.assertIn("max 500 lines <= 500", stdout.getvalue())

    def test_all_supported_code_and_script_extensions_fail_over_limit(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _init_git_repo(
                root,
                {
                    "a/TooLong.cs": _lines(501),
                    "a/TooLong.c": _lines(502),
                    "a/TooLong.h": _lines(503),
                    "a/too_long.py": _lines(504),
                    "a/too_long.ps1": _lines(505),
                    "a/too_long.SH": _lines(506),
                    "a/Short.cs": _lines(10),
                },
            )
            stdout = io.StringIO()
            stderr = io.StringIO()
            with redirect_stdout(stdout), redirect_stderr(stderr):
                code = checker.main(["--repo-root", str(root), "--max-lines", "500"])
            self.assertEqual(code, 1)
            err = stderr.getvalue()
            self.assertIn("6 file(s) exceed the 500-line limit", err)
            for name in (
                "a/too_long.SH",
                "a/too_long.ps1",
                "a/too_long.py",
                "a/TooLong.h",
                "a/TooLong.c",
                "a/TooLong.cs",
            ):
                self.assertIn(name, err)
            self.assertNotIn("a/Short.cs", err)

    def test_untracked_file_ignored_unless_requested(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _init_git_repo(root, {"src/Ok.cs": _lines(10)})
            (root / "src/Untracked.cs").write_bytes(_lines(501))

            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                self.assertEqual(checker.main(["--repo-root", str(root)]), 0)
                self.assertEqual(
                    checker.main(["--repo-root", str(root), "--include-untracked"]),
                    1,
                )

    def test_empty_repo_fails_cleanly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _init_git_repo(root, {"README.md": _lines(10)})
            stderr = io.StringIO()
            with redirect_stdout(io.StringIO()), redirect_stderr(stderr):
                code = checker.main(["--repo-root", str(root)])
            self.assertEqual(code, 2)
            self.assertIn("no matching code or script files", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
