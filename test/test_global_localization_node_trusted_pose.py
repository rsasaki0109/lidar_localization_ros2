"""The G2 node takes the supervisor's word on whether a reset is verified."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import global_localization_node as gln
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from global_localization_query import TrustedPose


def _status(name, level, **values):
    status = DiagnosticStatus(name=name, level=level)
    status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
    return DiagnosticArray(status=[status])


def test_an_unverified_reset_holds_the_trusted_pose():
    trusted = TrustedPose(min_inlier_ratio=0.5, samples=1)
    node = SimpleNamespace(trusted_pose=trusted, supervisor_name="/sup")

    def hear(*args, **values):
        gln.GlobalLocalizationNode._on_reset_verification(
            node, _status(*args, **values)
        )

    def track(stamp, x):
        trusted.observe_pose(stamp, x, 0.0)
        trusted.observe_alignment(stamp, True, 0.9)
        return trusted.pose[1]

    track(1.0, 1.0)
    track(2.0, 500.0)
    name = "sup: reset verification"
    since = {"last_scan_before_reset_sec": "1.000000000"}
    # Not the supervisor of this robot, or not its reset verification.
    hear("other: reset verification", DiagnosticStatus.ERROR, verified="false", **since)
    hear("sup: something", DiagnosticStatus.ERROR, verified="false", **since)
    assert track(3.0, 501.0) == 501.0
    hear(name, DiagnosticStatus.ERROR, verified="false", **since)
    assert track(4.0, 502.0) == 1.0
    hear(name, DiagnosticStatus.OK, verified="true")
    assert track(5.0, 503.0) == 503.0
    # Without a readable time it stays where it is.
    hear(name, DiagnosticStatus.ERROR, verified="false", last_scan_before_reset_sec="?")
    assert track(6.0, 504.0) == 503.0
