# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Preflight checks only: no discovery or camera operations are invoked."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

BINARY = str(Path(sys.argv.pop(1)).resolve())


class CommandLineChecks(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.addCleanup(self.temp.cleanup)

    def run_command(self, *args):
        return subprocess.run([BINARY, *args], cwd=self.root, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10)

    def test_help_without_device(self):
        result = self.run_command("--help")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("NEW_DIRECTORY", result.stdout)

    def test_invalid_arguments_fail_before_discovery(self):
        cases = [(), ("unknown",), ("record",), ("record", "--out"),
                 ("discover", "--out", "unused"),
                 ("record", "--out", "new", "--duration", "-1"),
                 ("record", "--out", "new", "--duration", "1.5"),
                 ("record", "--out", "new", "--bitrate", "0"),
                 ("record", "--out", "new", "--unexpected", "1")]
        for args in cases:
            with self.subTest(args=args):
                result = self.run_command(*args)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertFalse((self.root / "new").exists())

    def test_existing_directory_is_preserved(self):
        output = self.root / "recording"
        output.mkdir()
        marker = output / "keep.txt"
        marker.write_text("existing recording")
        result = self.run_command("record", "--out", str(output))
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("Refusing to overwrite", result.stderr)
        self.assertEqual(list(output.iterdir()), [marker])
        self.assertEqual(marker.read_text(), "existing recording")


if __name__ == "__main__":
    unittest.main()
