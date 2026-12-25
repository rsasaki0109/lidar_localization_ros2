"""The G2 node's search threads sleep, not spin, while they wait for each other."""

import os
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


@pytest.mark.parametrize("given, used", [(None, "passive"), ("active", "active")])
def test_openmp_wait_policy_defaults_to_passive(given, used):
    pytest.importorskip("rclpy")
    env = {k: v for k, v in os.environ.items() if k != "OMP_WAIT_POLICY"}
    if given:
        env["OMP_WAIT_POLICY"] = given
    # The runtime reads it when it is loaded: it has to be set before any C++ module.
    code = (
        "import os, sys\n"
        f"sys.path.insert(0, {str(SCRIPTS)!r})\n"
        "import global_localization_node\n"
        "print(os.environ['OMP_WAIT_POLICY'])\n"
        "print(any(m in sys.modules for m in ('bbs_cpp', 'g2_ndt_score', 'bbs3d_cpp')))"
    )
    out = subprocess.run(
        [sys.executable, "-c", code],
        env=env,
        stdout=subprocess.PIPE,
        text=True,
        check=True,
    ).stdout.split()
    assert out == [used, "False"]
