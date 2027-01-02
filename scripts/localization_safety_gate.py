#!/usr/bin/env python3
"""Stop the robot when the localizer's pose cannot be trusted.

Put it between the velocity source and the base: it forwards ``cmd_vel_in`` to
``cmd_vel_out`` while the localizer's runtime watchdog (``/diagnostics``) is healthy,
and publishes zero velocity instead when it is not, when the watchdog went silent,
or before it was first heard. The decision is localization_safety_gate_policy.py;
docs/runtime.md, "Stopping the robot when localization fails".

Outputs besides the gated velocity:

* ``~/allowed`` (std_msgs/Bool, transient local): true while commands pass;
* ``/diagnostics``: ``<node>: safety gate``, OK running, WARN slowed, ERROR stopped;
* ``~/reset`` (std_srvs/Trigger): clear a latched stop (``latch: true``).

While stopped it publishes zero at ``stop_publish_rate_hz`` (also with no input),
so a base that keeps its last command still stops.
"""

from __future__ import annotations

import contextlib
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import localization_safety_gate_policy as gate_policy


def diagnostic_level(value) -> int:
    """DiagnosticStatus.level as an int: rclpy gives the byte field as bytes."""
    if isinstance(value, (bytes, bytearray)):
        return value[0] if value else 0
    return int(value)


def scaled(msg, scale: float):
    """A copy of a Twist or TwistStamped with every component scaled."""
    out = type(msg)()
    if hasattr(msg, "header"):
        out.header = msg.header
        src, dst = msg.twist, out.twist
    else:
        src, dst = msg, out
    for part in ("linear", "angular"):
        for axis in ("x", "y", "z"):
            setattr(getattr(dst, part), axis, getattr(getattr(src, part), axis) * scale)
    return out


def main(argv=None) -> int:  # pragma: no cover - needs a ROS graph
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import Twist, TwistStamped
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger

    rclpy.init(args=argv)
    node = Node("localization_safety_gate")
    declare = node.declare_parameter
    defaults = gate_policy.GateParams()
    stop_tasks = declare("stop_tasks", ", ".join(defaults.stop_tasks)).value
    params = gate_policy.GateParams(
        stop_tasks=gate_policy.parse_stop_tasks(stop_tasks),
        stop_level=int(declare("stop_level", defaults.stop_level).value),
        health_timeout_sec=float(
            declare("health_timeout_sec", defaults.health_timeout_sec).value
        ),
        resume_hold_sec=float(
            declare("resume_hold_sec", defaults.resume_hold_sec).value
        ),
        latch=bool(declare("latch", defaults.latch).value),
        warn_speed_scale=float(
            declare("warn_speed_scale", defaults.warn_speed_scale).value
        ),
        localizer_name=str(declare("localizer_name", defaults.localizer_name).value),
        stop_until_localized=bool(
            declare("stop_until_localized", defaults.stop_until_localized).value
        ),
        stop_on_unverified_reset=bool(
            declare("stop_on_unverified_reset", defaults.stop_on_unverified_reset).value
        ),
        hold_until_reset_verified=bool(
            declare(
                "hold_until_reset_verified", defaults.hold_until_reset_verified
            ).value
        ),
        supervisor_name=str(declare("supervisor_name", defaults.supervisor_name).value),
    )
    health_topic = declare("health_topic", "/diagnostics").value
    cmd_in = declare("cmd_vel_in", "cmd_vel_in").value
    cmd_out = declare("cmd_vel_out", "cmd_vel_out").value
    stamped = bool(declare("stamped", False).value)
    rate = float(declare("stop_publish_rate_hz", 10.0).value)
    period = float(declare("evaluate_period_sec", 0.1).value)

    policy = gate_policy.SafetyGatePolicy(params)
    msg_type = TwistStamped if stamped else Twist
    out_pub = node.create_publisher(msg_type, cmd_out, 10)
    latched_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    allowed_pub = node.create_publisher(Bool, "~/allowed", latched_qos)
    diag_pub = node.create_publisher(DiagnosticArray, "/diagnostics", 10)
    status_name = f"{node.get_name()}: safety gate"
    # Foxy's rclpy has no Node.get_fully_qualified_name.
    hardware_id = f"{node.get_namespace().rstrip('/')}/{node.get_name()}"

    current = {"decision": None, "last_zero": 0.0, "last_diag": 0.0}

    def zero():
        msg = msg_type()
        if stamped:
            msg.header.stamp = node.get_clock().now().to_msg()
        out_pub.publish(msg)
        current["last_zero"] = time.monotonic()

    def publish_diagnostics(decision):
        array = DiagnosticArray()
        array.header.stamp = node.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.name = status_name
        status.hardware_id = hardware_id
        if not decision.allowed:
            status.level = DiagnosticStatus.ERROR
        elif decision.scale < 1.0:
            status.level = DiagnosticStatus.WARN
        else:
            status.level = DiagnosticStatus.OK
        status.message = f"{decision.state}: {decision.reason}"
        status.values = [
            KeyValue(key="allowed", value=str(decision.allowed).lower()),
            KeyValue(key="state", value=decision.state),
            KeyValue(key="speed_scale", value=f"{decision.scale:.2f}"),
            KeyValue(key="latched", value=str(policy.latched).lower()),
        ]
        array.status = [status]
        diag_pub.publish(array)
        current["last_diag"] = time.monotonic()

    def evaluate():
        now = time.monotonic()
        decision = policy.evaluate(now)
        previous = current["decision"]
        current["decision"] = decision
        if previous is None or (previous.allowed, previous.state) != (
            decision.allowed,
            decision.state,
        ):
            allowed_pub.publish(Bool(data=decision.allowed))
            # rclpy allows one severity per call site.
            text = f"safety gate {decision.state}: {decision.reason}"
            if decision.allowed:
                node.get_logger().info(text)
            else:
                node.get_logger().warning(text)
            publish_diagnostics(decision)
            if not decision.allowed:
                zero()
        elif now - current["last_diag"] >= 1.0:
            publish_diagnostics(decision)
        if (
            not decision.allowed
            and rate > 0
            and now - current["last_zero"] >= 1.0 / rate
        ):
            zero()

    def on_health(msg):
        now = time.monotonic()
        for status in msg.status:
            policy.update(
                now,
                status.name,
                diagnostic_level(status.level),
                status.message,
                {item.key: item.value for item in status.values},
            )

    def on_cmd(msg):
        decision = current["decision"] or policy.evaluate(time.monotonic())
        if not decision.allowed:
            zero()
        elif decision.scale < 1.0:
            out_pub.publish(scaled(msg, decision.scale))
        else:
            out_pub.publish(msg)

    def on_reset(_request, response):
        cleared, why = policy.reset(time.monotonic())
        response.success = cleared
        response.message = why
        node.get_logger().info(f"reset: {why}")
        evaluate()
        return response

    node.create_subscription(DiagnosticArray, health_topic, on_health, 50)
    node.create_subscription(msg_type, cmd_in, on_cmd, 10)
    node.create_service(Trigger, "~/reset", on_reset)
    node.create_timer(period, evaluate)
    node.get_logger().info(
        f"gating {cmd_in} -> {cmd_out} on {health_topic}: stop on "
        f"{', '.join(params.stop_tasks)} at level >= {params.stop_level}, "
        f"health timeout {params.health_timeout_sec:.1f} s, resume after "
        f"{params.resume_hold_sec:.1f} s{', latched' if params.latch else ''}"
        + (
            f", until {params.supervisor_name} verified its reset"
            if params.hold_until_reset_verified or params.stop_on_unverified_reset
            else ""
        )
    )
    evaluate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # A second SIGINT (launch shutting down) may land while tearing down.
        with contextlib.suppress(KeyboardInterrupt):
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
