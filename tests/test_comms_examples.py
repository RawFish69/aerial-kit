from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]


def test_protocol_examples_run_without_hardware() -> None:
    examples = [
        ROOT / "examples/comms/crsf_channels.py",
        ROOT / "examples/comms/akp_hello.py",
        ROOT / "examples/comms/mavlink_status.py",
        ROOT / "examples/comms/msp_info.py",
    ]
    for example in examples:
        result = subprocess.run(
            [sys.executable, str(example), "--demo"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
        assert result.stdout.strip()


@pytest.mark.parametrize(
    "example, arguments",
    [
        ("akp_hello.py", ["--port", "/dev/does-not-exist"]),
        ("crsf_channels.py", ["--port", "/dev/does-not-exist"]),
        ("crsf_channels.py", []),
        ("msp_info.py", ["--port", "/dev/does-not-exist"]),
        ("mavlink_status.py", ["--host", "127.0.0.1:not-a-port"]),
    ],
)
def test_protocol_examples_fail_without_a_traceback(
    example: str, arguments: list[str]
) -> None:
    result = subprocess.run(
        [sys.executable, str(ROOT / "examples/comms" / example), *arguments],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert "Traceback" not in result.stderr
    assert example in result.stderr
