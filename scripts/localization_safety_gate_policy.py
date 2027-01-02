#!/usr/bin/env python3
"""ROS-free decision of the localization safety gate (localization_safety_gate.py).

The gate sits between a velocity source (Nav2, a teleop) and the robot base. It
lets velocity commands through only while the localizer's runtime watchdog says
the pose can be trusted, and sends zero velocity otherwise. Its inputs are the
watchdog's ``<node>: <task>`` statuses on ``/diagnostics`` (docs/runtime.md,
"Runtime health watchdog"); times are a monotonic clock in seconds, so the
decision is the same with a bag's ``/clock``.

Fail-safe: the robot is stopped

* before the first watchdog status arrives (the localizer is not up yet);
* when no watchdog status arrived for ``health_timeout_sec`` (the localizer died,
  hangs as a whole, or its watchdog is off);
* until scans matched the map once since the localizer started (``stop_until_localized``):
  before that the pose is missing or only what was given;
* while a task of ``stop_tasks`` is at ``stop_level`` or worse (ERROR by default:
  lost, LiDAR stopped, a stuck scan callback, a clock rewind).

The robot is also stopped while the reinitialization supervisor reports a reset it
published but has not verified (its ``<supervisor>: reset verification`` status at
``stop_level`` or worse), unless ``stop_on_unverified_reset`` is off. Without a
supervisor nothing is waited for; with ``hold_until_reset_verified`` the robot also
stops when that status is missing or older than ``health_timeout_sec``. A reset can put the
localizer on a pose a few metres off along a road that it then tracks with good
fitness; the supervisor's cross-check is what tells it apart.

It resumes once every task stayed below ``stop_level`` for ``resume_hold_sec``, or,
with ``latch``, only after a reset (a person checked the robot). A stop before
the localizer was ever good (startup) never latches. While a stop task is at WARN,
commands are scaled by ``warn_speed_scale`` (1.0: unchanged).
"""

from __future__ import annotations

from dataclasses import dataclass, field

LOCALIZATION_TASK = "localization"
# Its value that turns "true" once scans matched the map (runtime_health_monitor.hpp).
CONFIRMED_KEY = "confirmed_since_start"
# The watchdog tasks that mean the pose may be wrong or stale.
DEFAULT_STOP_TASKS = (LOCALIZATION_TASK, "cloud input", "processing", "time")
LEVEL_NAMES = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}

STATE_WAITING = "waiting"
STATE_RUNNING = "running"
STATE_SLOW = "slow"
STATE_STOPPED = "stopped"
STATE_RESUMING = "resuming"
STATE_LATCHED = "latched"


@dataclass(frozen=True)
class GateParams:
    stop_tasks: tuple = DEFAULT_STOP_TASKS
    stop_level: int = 2
    health_timeout_sec: float = 3.0
    resume_hold_sec: float = 2.0
    latch: bool = False
    warn_speed_scale: float = 1.0
    # Only the statuses of this node: the name every launch file of this package
    # gives the localizer. "" takes any node's tasks of the watchdog's names, so
    # another node's "<name>: localization" status would stop the robot too.
    localizer_name: str = "lidar_localization"
    # Stop until the localizer reports that scans matched the map since its start. Needs
    # "localization" in stop_tasks; a localizer that does not report it is not waited for.
    stop_until_localized: bool = True
    # Stop while the supervisor reports a reset it has not verified (see the module doc).
    stop_on_unverified_reset: bool = True
    # The same, and also when the supervisor's report is missing or old.
    hold_until_reset_verified: bool = False
    supervisor_name: str = "reinitialization_supervisor_node"


@dataclass(frozen=True)
class GateDecision:
    allowed: bool
    scale: float
    state: str
    reason: str


@dataclass
class _Task:
    level: int
    message: str
    values: dict = field(default_factory=dict)


@dataclass
class SafetyGatePolicy:
    params: GateParams = field(default_factory=GateParams)
    tasks: dict = field(default_factory=dict)
    last_health_sec: float | None = None
    ever_ok: bool = False
    stopped: bool = True
    last_bad_sec: float | None = None
    latched: bool = False
    stop_reason: str = ""
    verification: _Task | None = None
    last_verification_sec: float | None = None

    def update(
        self,
        now: float,
        status_name: str,
        level: int,
        message: str,
        values: dict | None = None,
    ) -> None:
        """One DiagnosticStatus from /diagnostics; other publishers are ignored."""
        node, sep, task = str(status_name).rpartition(": ")
        if sep and task == RESET_VERIFICATION_TASK:
            wanted = self.params.supervisor_name.strip().lstrip("/")
            if not wanted or node.lstrip("/") == wanted:
                self.verification = _Task(int(level), str(message))
                self.last_verification_sec = now
            return
        if not sep or not node or task not in _WATCHDOG_TASKS:
            return
        wanted = self.params.localizer_name.strip().lstrip("/")
        if wanted and node.lstrip("/") != wanted:
            return
        self.tasks[task] = _Task(int(level), str(message), dict(values or {}))
        self.last_health_sec = now

    def reset(self, now: float) -> tuple[bool, str]:
        """Clear a latched stop: (cleared, why). Refused while still unhealthy."""
        if not self.latched:
            return False, "not latched"
        bad = self._bad(now)
        if bad:
            return False, f"still unhealthy: {bad}"
        self.latched = False
        self.last_bad_sec = now  # still wait resume_hold_sec from here
        return True, f"cleared; resuming after {self.params.resume_hold_sec:.1f} s"

    def _bad(self, now: float) -> str:
        """Why the robot must stop now, or ''."""
        p = self.params
        if self.last_health_sec is None:
            return "waiting for the localizer's health on /diagnostics"
        age = now - self.last_health_sec
        if age > p.health_timeout_sec:
            return (
                f"no localizer health for {age:.1f} s "
                f"(timeout {p.health_timeout_sec:.1f} s)"
            )
        for task in p.stop_tasks:
            state = self.tasks.get(task)
            if state is not None and state.level >= p.stop_level:
                name = LEVEL_NAMES.get(state.level, str(state.level))
                return f"{task} {name}: {state.message}"
        localization = self.tasks.get(LOCALIZATION_TASK)
        if (
            p.stop_until_localized
            and LOCALIZATION_TASK in p.stop_tasks
            and localization is not None
            and localization.values.get(CONFIRMED_KEY) == "false"
        ):
            return (
                "no scans matched the map since the localizer started "
                f"({localization.message})"
            )
        if p.hold_until_reset_verified:
            if self.last_verification_sec is None:
                return "waiting for the supervisor's reset verification on /diagnostics"
            age = now - self.last_verification_sec
            if age > p.health_timeout_sec:
                return (
                    f"no reset verification for {age:.1f} s "
                    f"(timeout {p.health_timeout_sec:.1f} s)"
                )
        if (
            (p.hold_until_reset_verified or p.stop_on_unverified_reset)
            and self.verification is not None
            and self.verification.level >= p.stop_level
        ):
            name = LEVEL_NAMES.get(
                self.verification.level, str(self.verification.level)
            )
            return f"{RESET_VERIFICATION_TASK} {name}: {self.verification.message}"
        return ""

    def evaluate(self, now: float) -> GateDecision:
        p = self.params
        bad = self._bad(now)
        if bad:
            if not self.stopped and self.ever_ok and p.latch:
                self.latched = True
            self.stopped = True
            self.last_bad_sec = now
            self.stop_reason = bad
            state = STATE_WAITING if not self.ever_ok else STATE_STOPPED
            if self.latched:
                state = STATE_LATCHED
            return GateDecision(False, 0.0, state, bad)
        if self.latched:
            return GateDecision(
                False,
                0.0,
                STATE_LATCHED,
                f"stopped for '{self.stop_reason}'; healthy again, call reset to drive",
            )
        if self.stopped and self.ever_ok and self.last_bad_sec is not None:
            waited = now - self.last_bad_sec
            if waited < p.resume_hold_sec:
                return GateDecision(
                    False,
                    0.0,
                    STATE_RESUMING,
                    f"healthy for {waited:.1f} of {p.resume_hold_sec:.1f} s",
                )
        self.stopped = False
        self.ever_ok = True
        warn = [
            task
            for task in p.stop_tasks
            if task in self.tasks and 1 <= self.tasks[task].level < p.stop_level
        ]
        if warn and p.warn_speed_scale < 1.0:
            first = self.tasks[warn[0]]
            return GateDecision(
                True,
                max(0.0, p.warn_speed_scale),
                STATE_SLOW,
                f"{warn[0]} WARN: {first.message}",
            )
        return GateDecision(True, 1.0, STATE_RUNNING, "localization healthy")


# The status the reinitialization supervisor publishes about its last reset.
RESET_VERIFICATION_TASK = "reset verification"

# Every task the localizer's watchdog publishes (runtime_health_monitor.hpp).
_WATCHDOG_TASKS = frozenset(
    {
        "cloud input",
        "imu input",
        "odom input",
        "twist input",
        "odom tf",
        "processing",
        "time",
        "localization",
        "pose consistency",
    }
)


def parse_stop_tasks(text: str) -> tuple:
    """'localization, cloud input' -> ('localization', 'cloud input')."""
    tasks = tuple(t.strip() for t in str(text).split(",") if t.strip())
    unknown = [t for t in tasks if t not in _WATCHDOG_TASKS]
    if unknown:
        raise ValueError(
            f"unknown watchdog task(s) {unknown}; known: {sorted(_WATCHDOG_TASKS)}"
        )
    return tasks


def input_health_params(
    tasks: str, health_timeout_sec: float, localizer_name: str
) -> GateParams:
    """For the supervisor, which holds its searches while the localizer's inputs fail.

    Its own unverified reset is no such fault: holding for it, it never verified it. Nor
    is a localizer that was never localized: that is what it searches for.
    """
    return GateParams(
        stop_tasks=parse_stop_tasks(tasks),
        health_timeout_sec=health_timeout_sec,
        resume_hold_sec=0.0,
        localizer_name=localizer_name,
        stop_until_localized=False,
        stop_on_unverified_reset=False,
    )
