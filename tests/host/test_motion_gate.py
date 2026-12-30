"""Build and run the motion gate host test against the production source."""
import os
import subprocess
from pathlib import Path

import pytest

from test_touch_save import find_cc

ROOT = Path(__file__).resolve().parents[2]


def test_motion_gate(tmp_path):
    cc = find_cc()
    if cc is None:
        pytest.skip("No host C compiler")
    exe = tmp_path / "motion_gate.exe"
    args = [cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"),
            str(ROOT / "tests/host/motion_gate_test.c"), str(ROOT / "src/motion_gate.c"), "-o", str(exe)]
    if os.name != "nt":
        args.append("-lm")
    subprocess.run(args, check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    print(result.stdout, end="")
