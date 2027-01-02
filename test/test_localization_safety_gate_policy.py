#!/usr/bin/env python3
"""Unit tests for the localization safety gate decision (no ROS)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import localization_safety_gate_policy as gp

NODE = "lidar_localization"
TASKS = (
    "cloud input",
    "imu input",
    "odom input",
    "twist input",
    "odom tf",
    "processing",
    "time",
    "localization",
)


def report(policy, now, levels=None, node=NODE):
    """One watchdog publication: every task OK unless levels says otherwise."""
    levels = levels or {}
    for task in TASKS:
        policy.update(now, f"{node}: {task}", levels.get(task, 0), f"{task} message")


def run(policy, start, end, levels=None, step=1.0):
    """Watchdog statuses every step from start to end; the last decision."""
    now = start
    decision = None
    while now <= end + 1e-9:
        report(policy, now, levels)
        decision = policy.evaluate(now)
        now += step
    return decision


class TestSafetyGatePolicy(unittest.TestCase):
    def test_stopped_until_the_first_health_then_running(self):
        policy = gp.SafetyGatePolicy()
        decision = policy.evaluate(0.0)
        self.assertFalse(decision.allowed)
        self.assertEqual(decision.state, gp.STATE_WAITING)
        self.assertIn("waiting", decision.reason)
        # The first healthy status lets commands through at once (startup).
        report(policy, 1.0)
        decision = policy.evaluate(1.0)
        self.assertTrue(decision.allowed)
        self.assertEqual(decision.scale, 1.0)
        self.assertEqual(decision.state, gp.STATE_RUNNING)

    def test_stopped_until_scans_matched_the_map_once(self):
        def localization(policy, now, confirmed, level=0):
            policy.update(
                now,
                f"{NODE}: localization",
                level,
                "waiting for an initial pose",
                {"confirmed_since_start": confirmed},
            )

        policy = gp.SafetyGatePolicy()
        report(policy, 0.0)
        # WARN without an initial pose, then OK with one no scan has matched yet.
        for now, level in ((0.0, 1), (1.0, 0)):
            localization(policy, now, "false", level)
            decision = policy.evaluate(now)
            self.assertFalse(decision.allowed)
            self.assertEqual(decision.state, gp.STATE_WAITING)
            self.assertIn("no scans matched the map", decision.reason)
        localization(policy, 2.0, "true")
        self.assertTrue(policy.evaluate(2.0).allowed)
        # The localizer restarted.
        localization(policy, 3.0, "false")
        self.assertFalse(policy.evaluate(3.0).allowed)
        for params in (
            gp.GateParams(stop_until_localized=False),
            # Without the localization task only the inputs stop the robot.
            gp.GateParams(stop_tasks=("cloud input",)),
            gp.input_health_params("cloud input, localization", 3.0, NODE),
        ):
            policy = gp.SafetyGatePolicy(params)
            localization(policy, 0.0, "false", 1)
            self.assertTrue(policy.evaluate(0.0).allowed)

    def test_error_on_a_stop_task_stops_and_resumes_after_the_hold(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(resume_hold_sec=2.0))
        self.assertTrue(run(policy, 0.0, 3.0).allowed)
        decision = run(policy, 4.0, 6.0, {"cloud input": 2})
        self.assertFalse(decision.allowed)
        self.assertEqual(decision.state, gp.STATE_STOPPED)
        self.assertIn("cloud input ERROR", decision.reason)
        # Healthy again at 7: held until 6 + 2.
        report(policy, 7.0)
        decision = policy.evaluate(7.0)
        self.assertFalse(decision.allowed)
        self.assertEqual(decision.state, gp.STATE_RESUMING)
        report(policy, 8.0)
        self.assertTrue(policy.evaluate(8.0).allowed)

    def test_each_default_stop_task_stops(self):
        for task in gp.DEFAULT_STOP_TASKS:
            policy = gp.SafetyGatePolicy()
            run(policy, 0.0, 2.0)
            decision = run(policy, 3.0, 3.0, {task: 2})
            self.assertFalse(decision.allowed, task)
        # STALE is worse than ERROR.
        policy = gp.SafetyGatePolicy()
        run(policy, 0.0, 2.0)
        decision = run(policy, 3.0, 3.0, {"localization": 3})
        self.assertFalse(decision.allowed)
        self.assertIn("STALE", decision.reason)

    def test_other_tasks_and_warnings_do_not_stop(self):
        policy = gp.SafetyGatePolicy()
        run(policy, 0.0, 2.0)
        decision = run(
            policy, 3.0, 6.0, {"imu input": 2, "odom tf": 2, "localization": 1}
        )
        self.assertTrue(decision.allowed)
        self.assertEqual(decision.scale, 1.0)
        # Another publisher's status on /diagnostics is not the localizer's.
        policy.update(7.0, "camera: localization", 2, "camera says lost")
        policy.update(7.0, "no separator", 2, "bad")
        self.assertTrue(policy.evaluate(7.0).allowed)
        # Unless any node is asked for.
        policy = gp.SafetyGatePolicy(gp.GateParams(localizer_name=""))
        run(policy, 0.0, 2.0)
        policy.update(3.0, "camera: localization", 2, "camera says lost")
        self.assertFalse(policy.evaluate(3.0).allowed)

    def test_silent_watchdog_stops_the_robot(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(health_timeout_sec=3.0))
        run(policy, 0.0, 5.0)
        self.assertTrue(policy.evaluate(7.9).allowed)
        decision = policy.evaluate(8.1)
        self.assertFalse(decision.allowed)
        self.assertIn("no localizer health for 3.1 s", decision.reason)

    def test_latch_needs_a_reset_once_healthy(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(latch=True, resume_hold_sec=1.0))
        run(policy, 0.0, 2.0)
        run(policy, 3.0, 4.0, {"localization": 2})
        # Still unhealthy: a reset is refused.
        cleared, why = policy.reset(4.5)
        self.assertFalse(cleared)
        self.assertIn("still unhealthy", why)
        decision = run(policy, 5.0, 20.0)
        self.assertFalse(decision.allowed)
        self.assertEqual(decision.state, gp.STATE_LATCHED)
        self.assertIn("call reset", decision.reason)
        cleared, why = policy.reset(20.5)
        self.assertTrue(cleared, why)
        self.assertFalse(policy.reset(20.6)[0])  # nothing left to clear
        self.assertFalse(run(policy, 21.0, 21.0).allowed)  # the hold
        self.assertTrue(run(policy, 22.0, 22.0).allowed)

    def test_a_startup_wait_never_latches(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(latch=True))
        self.assertFalse(policy.evaluate(0.0).allowed)
        self.assertTrue(run(policy, 1.0, 1.0).allowed)
        self.assertFalse(policy.latched)

    def test_warn_scales_when_asked(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(warn_speed_scale=0.3))
        run(policy, 0.0, 2.0)
        decision = run(policy, 3.0, 3.0, {"localization": 1})
        self.assertTrue(decision.allowed)
        self.assertAlmostEqual(decision.scale, 0.3)
        self.assertEqual(decision.state, gp.STATE_SLOW)
        self.assertEqual(run(policy, 4.0, 4.0).scale, 1.0)

    def test_stop_on_warn_and_custom_tasks(self):
        params = gp.GateParams(
            stop_tasks=gp.parse_stop_tasks("localization, odom tf"), stop_level=1
        )
        policy = gp.SafetyGatePolicy(params)
        run(policy, 0.0, 2.0)
        self.assertFalse(run(policy, 3.0, 3.0, {"odom tf": 1}).allowed)
        policy = gp.SafetyGatePolicy(params)
        run(policy, 0.0, 2.0)
        self.assertTrue(run(policy, 3.0, 3.0, {"cloud input": 2}).allowed)
        with self.assertRaises(ValueError):
            gp.parse_stop_tasks("localisation")

    def test_localizer_name_selects_one_node(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(localizer_name="/robot1_loc"))
        report(policy, 0.0, node="robot2_loc")
        self.assertFalse(policy.evaluate(0.0).allowed)  # still waiting
        report(policy, 1.0, node="robot1_loc")
        self.assertTrue(policy.evaluate(1.0).allowed)
        report(policy, 2.0, {"localization": 2}, node="robot2_loc")
        self.assertTrue(policy.evaluate(2.0).allowed)


class TestResetVerificationHold(unittest.TestCase):
    SUPERVISOR = "reinitialization_supervisor_node"

    def verification(self, policy, now, level, node=SUPERVISOR):
        policy.update(now, f"{node}: reset verification", level, "message")

    def test_an_unverified_reset_stops_by_default(self):
        # Koide outdoor_kidnap_a: a reset 160 m off whose scans were then accepted for
        # 5 s. The supervisor had not verified it; the gate opened for 12.6 s.
        policy = gp.SafetyGatePolicy()
        report(policy, 1.0)
        self.assertTrue(
            policy.evaluate(1.0).allowed
        )  # no supervisor: nothing to wait for
        self.verification(policy, 2.0, 2)
        for now in (2.0, 4.0, 60.0):  # also when the supervisor has died since
            report(policy, now)
            decision = policy.evaluate(now)
            self.assertFalse(decision.allowed)
            self.assertIn("reset verification ERROR", decision.reason)
        self.verification(policy, 61.0, 0)
        report(policy, 61.0)
        self.assertFalse(policy.evaluate(61.0).allowed)
        report(policy, 63.0)
        self.assertTrue(policy.evaluate(63.0).allowed)
        # Verified once, a silent supervisor does not stop it.
        report(policy, 90.0)
        self.assertTrue(policy.evaluate(90.0).allowed)

    def test_the_supervisor_does_not_wait_for_its_own_verification(self):
        policy = gp.SafetyGatePolicy(
            gp.input_health_params("cloud input,processing", 3.0, NODE)
        )
        report(policy, 1.0)
        self.verification(policy, 1.0, 2)
        self.assertTrue(policy.evaluate(1.0).allowed)
        report(policy, 2.0, {"cloud input": 2})
        self.assertFalse(policy.evaluate(2.0).allowed)

    def test_an_unverified_reset_is_ignored_when_asked(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(stop_on_unverified_reset=False))
        report(policy, 1.0)
        self.verification(policy, 1.0, 2)
        self.assertTrue(policy.evaluate(1.0).allowed)

    def test_stopped_until_the_supervisor_verified_its_reset(self):
        policy = gp.SafetyGatePolicy(
            gp.GateParams(hold_until_reset_verified=True, resume_hold_sec=2.0)
        )
        report(policy, 1.0)
        decision = policy.evaluate(1.0)
        self.assertFalse(decision.allowed)
        self.assertIn("reset verification", decision.reason)
        self.verification(policy, 1.0, 0)
        self.assertTrue(policy.evaluate(1.0).allowed)
        # A reset the localizer tracks well but the supervisor has not verified.
        report(policy, 2.0)
        self.verification(policy, 2.0, 2)
        decision = policy.evaluate(2.0)
        self.assertFalse(decision.allowed)
        self.assertIn("reset verification ERROR", decision.reason)
        # Another node's status of the same name does not clear it.
        self.verification(policy, 3.0, 0, node="other_node")
        report(policy, 3.0)
        self.assertFalse(policy.evaluate(3.0).allowed)
        # Verified: resumes after the hold.
        report(policy, 4.0)
        self.verification(policy, 4.0, 0)
        self.assertFalse(policy.evaluate(4.0).allowed)
        report(policy, 6.0)
        self.verification(policy, 6.0, 0)
        self.assertTrue(policy.evaluate(6.0).allowed)

    def test_a_silent_supervisor_stops_the_robot(self):
        policy = gp.SafetyGatePolicy(gp.GateParams(hold_until_reset_verified=True))
        report(policy, 1.0)
        self.verification(policy, 1.0, 0)
        self.assertTrue(policy.evaluate(1.0).allowed)
        report(policy, 5.0)
        decision = policy.evaluate(5.0)
        self.assertFalse(decision.allowed)
        self.assertIn("no reset verification", decision.reason)

    def test_a_verification_status_is_not_a_watchdog_task(self):
        policy = gp.SafetyGatePolicy()
        self.verification(policy, 1.0, 0, node=NODE)
        self.assertFalse(policy.evaluate(1.0).allowed)  # still waiting for health


class TestScaled(unittest.TestCase):
    def test_scaled_copies_twist_and_twist_stamped(self):
        try:
            from geometry_msgs.msg import Twist, TwistStamped
        except ImportError:  # pragma: no cover - ROS not sourced
            self.skipTest("geometry_msgs not available")
        import localization_safety_gate as gate

        twist = Twist()
        twist.linear.x, twist.angular.z = 1.0, -0.5
        out = gate.scaled(twist, 0.5)
        self.assertEqual((out.linear.x, out.angular.z), (0.5, -0.25))
        self.assertEqual(twist.linear.x, 1.0)  # the input is not changed
        stamped = TwistStamped()
        stamped.header.frame_id = "base_link"
        stamped.twist.linear.y = 2.0
        out = gate.scaled(stamped, 0.25)
        self.assertEqual(out.twist.linear.y, 0.5)
        self.assertEqual(out.header.frame_id, "base_link")


def test_scripts_do_not_call_the_node_name_method_foxy_lacks():
    scripts = Path(__file__).resolve().parents[1] / "scripts"
    users = [
        p.name
        for p in scripts.glob("*.py")
        if ".get_fully_qualified_name(" in p.read_text()
    ]
    assert users == []


if __name__ == "__main__":
    unittest.main()
