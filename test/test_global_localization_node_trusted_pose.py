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


def test_a_poor_map_wide_answer_is_compared_with_the_trusted_place():
    """Koide outdoor_kidnap_a, 180 s: 2.6 was alone on the map, 161 m off."""
    node = gln.GlobalLocalizationNode.__new__(gln.GlobalLocalizationNode)
    node.near_search_sharpen_fitness = 0.5
    node.trusted_pose = SimpleNamespace(pose=(10.0, 0.0, 0.0))
    node.engine = SimpleNamespace(config=SimpleNamespace(near_search_radius_m=100.0))
    node._names_a_place = lambda ranked: True
    fitness = {}
    searched = []

    def query_near(points, stamp, prior, roll, pitch, around="trusted_pose"):
        searched.append((around, prior))
        found = fitness[around]
        return {
            "around": around,
            "candidates": []
            if found is None
            else [{"x": prior[1], "y": prior[2], "registration_fitness": found}],
        }

    node._query_near = query_near

    def look(x, top, trusted, wide):
        searched.clear()
        fitness.update(trusted_pose=trusted, map_wide_answer=wide)
        ranked = [{"x": x, "y": 0.0, "registration_fitness": top}]
        near = node._second_look(None, 20.0, ranked, 0.0, 0.0)
        return near, [around for around, _ in searched]

    near, areas = look(500.0, 2.6, 0.06, 0.44)
    assert near["around"] == "trusted_pose" and near["map_wide_fitness"] == 0.44
    assert sorted(areas) == ["map_wide_answer", "trusted_pose"]
    # The map-wide place fits better after all, or nothing was found near the robot.
    assert look(500.0, 2.6, 0.6, 0.44)[0]["around"] == "map_wide_answer"
    assert look(500.0, 2.6, None, 0.44)[0]["around"] == "map_wide_answer"
    # Inside the trusted area one search is enough; a good fit needs none.
    assert look(50.0, 2.6, 0.06, 0.44)[1] == ["map_wide_answer"]
    assert look(500.0, 0.4, 0.06, 0.3) == (None, [])
    node.trusted_pose.pose = None
    assert look(500.0, 2.6, 0.06, 0.44)[1] == ["map_wide_answer"]
