"""The Wii Remote's protocol and sensor maths (runtime/input/wiimote_proto.h, written from Wiibrew and SDL's Wii
driver): the test in t_wiimote.c, built with the C compiler at hand against our copy. No remote is needed: the
sensors' maths (the MotionPlus' scales and rest zero, the two grips' axis maps — checked against the chain
SDL's driver -> input_motion_axes — and the tilt-derived rate of a remote without a MotionPlus) is what carries the
motion, and it is all this checks. The remote's own reports are Wiibrew's documented bit layouts, built in the test.

Usage: uv run pytest tests
"""

import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def test_wiimote_protocol(tmp_path: Path) -> None:
    cc = shutil.which("clang") or shutil.which("cc") or shutil.which("gcc")
    if not cc:
        pytest.skip("no C compiler")
    exe = tmp_path / "t_wiimote.exe"
    libm = [] if os.name == "nt" else ["-lm"]
    subprocess.run([cc, "-O1", f"-I{ROOT / 'runtime/input'}", str(ROOT / "tests/runtime/t_wiimote.c"), "-o", str(exe), *libm],
                   check=True)  # fmt: skip
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=False)
    assert out.returncode == 0 and " 0 failed" in out.stdout, out.stdout
