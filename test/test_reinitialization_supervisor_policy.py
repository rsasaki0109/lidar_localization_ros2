#!/usr/bin/env python3
"""Regression tests for the G3 reinitialization guard policy.

These encode the Decision Gates from docs/dev/global_localization_roadmap.md as
adversarial sequences. They are the "regression test that fails on unsafe
publication or false acceptance" the roadmap requires, and they exist because
the Phase 3 degraded-acceptance work proved that a closed recovery loop can
diverge if its bounds can be reset by the very acts they bound.
"""

import math
import sys
from dataclasses import replace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))


import reinitialization_supervisor_policy as rsp


def test_shadow_relative_motion_ignores_constant_global_transform():
    # Candidate fixes and odometry have different absolute origins/yaws, but
    # describe the same 5 m forward move and 20 degree turn.
    first_candidate = (100.0, -40.0, math.radians(70.0))
    second_candidate = (
        100.0 + 5.0 * math.cos(math.radians(70.0)),
        -40.0 + 5.0 * math.sin(math.radians(70.0)),
        math.radians(90.0),
    )
    first_odom = (-3.0, 8.0, math.radians(-30.0))
    second_odom = (
        -3.0 + 5.0 * math.cos(math.radians(-30.0)),
        8.0 + 5.0 * math.sin(math.radians(-30.0)),
        math.radians(-10.0),
    )
    mismatch = rsp.compare_shadow_relative_motion(
        first_candidate, second_candidate, first_odom, second_odom
    )
    assert mismatch.translation_m < 1.0e-9
    assert mismatch.yaw_deg < 1.0e-9


def test_shadow_relative_motion_rejects_alias_jump_and_wrong_turn():
    mismatch = rsp.compare_shadow_relative_motion(
        (0.0, 0.0, 0.0),
        (80.0, 30.0, math.radians(100.0)),
        (10.0, 20.0, math.radians(40.0)),
        (13.0, 20.0, math.radians(45.0)),
    )
    assert mismatch.translation_m > 80.0
    assert mismatch.yaw_deg > 90.0


def test_shadow_motion_gate_withholds_until_required_consistent_sequence():
    gate = rsp.BbsShadowMotionGate(
        required_samples=3, max_translation_mismatch_m=1.0, max_yaw_mismatch_deg=5.0
    )
    assert not gate.observe((0.0, 0.0, 0.0), (10.0, 5.0, 0.4)).publish_allowed
    second = gate.observe(
        (2.0, 0.0, 0.0), (10.0 + 2.0 * math.cos(0.4), 5.0 + 2.0 * math.sin(0.4), 0.4)
    )
    assert second.consistent_samples == 2
    assert not second.publish_allowed
    third = gate.observe(
        (4.0, 0.0, 0.0), (10.0 + 4.0 * math.cos(0.4), 5.0 + 4.0 * math.sin(0.4), 0.4)
    )
    assert third.publish_allowed
    assert third.consistent_samples == 3


def test_shadow_motion_gate_alias_resets_streak_and_reset_clears_history():
    gate = rsp.BbsShadowMotionGate(2, 2.0, 10.0)
    gate.observe((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    rejected = gate.observe((100.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert not rejected.publish_allowed
    assert rejected.consistent_samples == 1
    gate.reset()
    primed = gate.observe((101.0, 0.0, 0.0), (2.0, 0.0, 0.0))
    assert not primed.publish_allowed
    assert primed.mismatch is None


def run(
    params,
    ticks,
    *,
    requested,
    candidate_score=None,
    query_latency=1,
    fitness=None,
    dt=1.0,
    inputs_healthy=None,
):
    """Drive the policy like the node would and return the event stream.

    ``requested``/``candidate_score`` may be constants or callables of ``now``.
    A query reply (``candidate_score``) is delivered exactly once, ``query_latency``
    ticks after each ACTION_QUERY, mimicking a single service response.
    ``fitness`` is a callable(now, last_reset_sec) or constant (lower is better).
    ``inputs_healthy`` is a constant or callable(now): the watchdog's input health.
    """
    state = rsp.initial_state()
    events = []
    deliver_at = None
    last_reset_sec = None

    def value(spec, *args):
        return spec(*args) if callable(spec) else spec

    for i in range(ticks):
        now = i * dt
        req = bool(value(requested, now))
        score = None
        if deliver_at is not None and i == deliver_at:
            score = value(candidate_score, now)
            deliver_at = None
        fit = None
        if fitness is not None:
            fit = fitness(now, last_reset_sec) if callable(fitness) else fitness
        obs = rsp.SupervisorObservation(
            now,
            req,
            best_candidate_score=score,
            best_fitness=fit,
            inputs_healthy=value(inputs_healthy, now),
        )
        dec = rsp.decide(params, state, obs)
        state = dec.state
        events.append((now, dec.action, dec.reason, state.name))
        if dec.action == rsp.ACTION_QUERY:
            deliver_at = i + query_latency
        if dec.action == rsp.ACTION_PUBLISH_RESET:
            last_reset_sec = now
    return events


def actions(events):
    # Tolerates both the 4-tuple events from run() and the 5-tuple events from
    # run_ranked() (which also carries the published candidate_index).
    return [e[1] for e in events]


def reset_times(events):
    return [e[0] for e in events if e[1] == rsp.ACTION_PUBLISH_RESET]


# --- Gate: nothing happens without a sustained request -----------------------


def test_transient_request_blip_never_queries_or_publishes():
    params = rsp.SupervisorParams(request_debounce_sec=2.0)
    # Request asserted for one second only (< debounce), then gone.
    events = run(params, 30, requested=lambda now: now < 1.0, candidate_score=0.99)
    assert rsp.ACTION_QUERY not in actions(events)
    assert rsp.ACTION_PUBLISH_RESET not in actions(events)


def test_no_request_is_pure_tracking():
    events = run(rsp.SupervisorParams(), 20, requested=False, candidate_score=0.99)
    assert set(actions(events)) == {rsp.ACTION_NONE}


# --- Gate: happy path publishes once and stands down on recovery -------------


def test_sustained_request_strong_candidate_publishes_once_then_recovers():
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
    )

    # Fitness is bad until a reset lands, then recovers a couple ticks later.
    def fitness(now, last_reset_sec):
        if last_reset_sec is None:
            return 9.0
        return 0.4 if now - last_reset_sec >= 2.0 else 9.0

    events = run(params, 40, requested=True, candidate_score=0.95, fitness=fitness)
    assert len(reset_times(events)) == 1
    reasons = [r for (_, _, r, _) in events]
    assert "recovery_confirmed" in reasons
    # Even though the request line stays high after recovery, the supervisor
    # stands down and does not re-fire (edge-triggered on the next problem).
    recovery_i = reasons.index("recovery_confirmed")
    after = actions(events)[recovery_i + 1 :]
    assert rsp.ACTION_QUERY not in after
    assert rsp.ACTION_PUBLISH_RESET not in after
    assert events[-1][3] == rsp.STATE_STANDDOWN


def test_recovery_confirmation_requires_consecutive_low_fitness():
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        recovery_confirmation_samples=3,
        settle_timeout_sec=8.0,
        max_attempts=1,
        enable_confirm_cross_check=False,
    )

    # One transient low-fitness sample is followed by a bad sample, then the pose
    # becomes genuinely stable. Only the stable run should confirm recovery.
    def fitness(now, last_reset_sec):
        if last_reset_sec is None:
            return 9.0
        age = now - last_reset_sec
        if 2.0 <= age < 3.0:
            return 0.4
        if age >= 5.0:
            return 0.4
        return 9.0

    events = run(params, 40, requested=True, candidate_score=0.95, fitness=fitness)
    reasons = [r for (_, _, r, _) in events]
    assert "recovery_confirmed" in reasons
    assert (
        events[reasons.index("recovery_confirmed")][0] >= reset_times(events)[0] + 7.0
    )


def test_recovery_confirmation_does_not_double_count_same_fitness_sample():
    params = rsp.SupervisorParams(
        recovery_fitness_threshold=1.5,
        recovery_confirmation_samples=2,
        settle_timeout_sec=10.0,
        enable_confirm_cross_check=False,
    )
    state = rsp.SupervisorState(
        name=rsp.STATE_SETTLING,
        attempts=1,
        last_reset_sec=100.0,
        candidate_scores=(0.9,),
    )
    obs = rsp.SupervisorObservation(
        now_sec=101.0,
        reinitialization_requested=True,
        best_fitness=0.4,
        fitness_observed_sec=101.0,
    )
    first = rsp.decide(params, state, obs)
    assert first.state.name == rsp.STATE_SETTLING
    assert first.state.recovery_evidence_count == 1

    duplicate = rsp.decide(
        params,
        first.state,
        rsp.SupervisorObservation(
            now_sec=101.5,
            reinitialization_requested=True,
            best_fitness=0.4,
            fitness_observed_sec=101.0,
        ),
    )
    assert duplicate.state.name == rsp.STATE_SETTLING
    assert duplicate.state.recovery_evidence_count == 1

    second = rsp.decide(
        params,
        duplicate.state,
        rsp.SupervisorObservation(
            now_sec=102.0,
            reinitialization_requested=True,
            best_fitness=0.4,
            fitness_observed_sec=102.0,
        ),
    )
    assert second.reason == "recovery_confirmed"
    assert second.state.name == rsp.STATE_STANDDOWN


def test_recovery_confirmation_requires_stable_tracking_when_available():
    params = rsp.SupervisorParams(
        recovery_fitness_threshold=1.5,
        recovery_confirmation_samples=2,
        settle_timeout_sec=10.0,
        enable_confirm_cross_check=False,
    )
    state = rsp.SupervisorState(
        name=rsp.STATE_SETTLING,
        attempts=1,
        last_reset_sec=100.0,
        candidate_scores=(0.9,),
    )

    degraded = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=False,
            best_fitness=0.4,
            fitness_observed_sec=101.0,
            stable_tracking=False,
        ),
    )
    assert degraded.state.name == rsp.STATE_SETTLING
    assert degraded.state.recovery_evidence_count == 0

    first_ok = rsp.decide(
        params,
        degraded.state,
        rsp.SupervisorObservation(
            now_sec=102.0,
            reinitialization_requested=False,
            best_fitness=0.4,
            fitness_observed_sec=102.0,
            stable_tracking=True,
        ),
    )
    assert first_ok.state.name == rsp.STATE_SETTLING
    assert first_ok.state.recovery_evidence_count == 1

    second_ok = rsp.decide(
        params,
        first_ok.state,
        rsp.SupervisorObservation(
            now_sec=103.0,
            reinitialization_requested=False,
            best_fitness=0.4,
            fitness_observed_sec=103.0,
            stable_tracking=True,
        ),
    )
    assert second_ok.reason == "recovery_confirmed"
    assert second_ok.state.name == rsp.STATE_STANDDOWN


# --- Gate: never publish an unsafe (low-score) candidate ---------------------


def test_weak_candidates_are_never_published():
    params = rsp.SupervisorParams(min_candidate_score=0.6, max_attempts=3)
    events = run(params, 80, requested=True, candidate_score=0.2, fitness=9.0)
    assert rsp.ACTION_PUBLISH_RESET not in actions(events)
    # And it must not query forever: it gives up after max_attempts.
    assert rsp.ACTION_GIVE_UP in actions(events)
    assert events[-1][3] == rsp.STATE_EXHAUSTED


def test_query_count_is_bounded_by_max_attempts_when_candidates_weak():
    params = rsp.SupervisorParams(min_candidate_score=0.6, max_attempts=3)
    events = run(params, 200, requested=True, candidate_score=0.2, fitness=9.0)
    assert actions(events).count(rsp.ACTION_QUERY) <= params.max_attempts


def test_scan_not_ready_reply_retries_without_spending_attempt_budget():
    params = rsp.SupervisorParams(max_attempts=1)
    waiting = rsp.SupervisorState(
        name=rsp.STATE_AWAIT_CANDIDATES, attempts=0, query_issued_sec=10.0
    )
    decision = rsp.decide(
        params,
        waiting,
        rsp.SupervisorObservation(
            now_sec=10.5,
            reinitialization_requested=True,
            candidate_scores=(),
            retryable_empty_reply=True,
        ),
    )
    assert decision.reason == "scan_not_ready"
    assert decision.state.name == rsp.STATE_AWAIT_QUERY
    assert decision.state.attempts == 0


# --- Gate: a confidently-wrong candidate cannot loop forever -----------------


def test_false_acceptance_does_not_loop_forever():
    # Strong score every time, but fitness never recovers: the classic
    # closed-loop blowup. Must be bounded by max_attempts, then give up.
    params = rsp.SupervisorParams(
        min_candidate_score=0.6, max_attempts=3, settle_timeout_sec=4.0
    )
    events = run(params, 300, requested=True, candidate_score=0.99, fitness=9.0)
    assert len(reset_times(events)) <= params.max_attempts
    assert rsp.ACTION_GIVE_UP in actions(events)
    assert events[-1][3] == rsp.STATE_EXHAUSTED


# --- Gate: reset publications respect the minimum spacing --------------------


def test_resets_respect_minimum_spacing():
    params = rsp.SupervisorParams(
        min_seconds_between_attempts=5.0, settle_timeout_sec=3.0, max_attempts=5
    )
    events = run(params, 300, requested=True, candidate_score=0.99, fitness=9.0, dt=1.0)
    times = reset_times(events)
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert all(g >= 5.0 for g in gaps), gaps


# --- Gate: recovery clears the ceiling so a later problem gets a fresh budget -


def test_recovery_resets_attempt_budget_for_a_later_problem():
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        max_attempts=3,
        min_seconds_between_attempts=3.0,
        settle_timeout_sec=5.0,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
    )

    # Two separate problem episodes separated by a healthy stretch.
    def requested(now):
        return now < 20.0 or 40.0 <= now < 60.0

    # Recovers ~2 s after each reset.
    def fitness(now, last_reset_sec):
        if last_reset_sec is None:
            return 9.0
        return 0.4 if now - last_reset_sec >= 2.0 else 9.0

    events = run(params, 80, requested=requested, candidate_score=0.95, fitness=fitness)
    # One reset per episode, never exhausted (budget reset by the recovery between).
    assert len(reset_times(events)) == 2
    assert rsp.ACTION_GIVE_UP not in actions(events)


# --- Gate: exhausted latches until the problem clears, then re-arms -----------


def test_exhausted_latches_until_request_clears():
    params = rsp.SupervisorParams(min_candidate_score=0.6, max_attempts=2)

    # Unsolvable while requested for the first 120 s, then the request clears.
    def requested(now):
        return now < 120.0

    events = run(params, 160, requested=requested, candidate_score=0.2, fitness=9.0)
    states = [s for (_, _, _, s) in events]
    assert rsp.STATE_EXHAUSTED in states
    # Once the request clears it must fall back to idle (re-armable), not stay stuck.
    assert events[-1][3] == rsp.STATE_IDLE


def test_decide_is_pure_same_inputs_same_outputs():
    params = rsp.SupervisorParams()
    state = rsp.initial_state()
    obs = rsp.SupervisorObservation(
        3.0, True, best_candidate_score=0.9, best_fitness=2.0
    )
    d1 = rsp.decide(params, state, obs)
    d2 = rsp.decide(params, state, obs)
    assert d1 == d2
    # Input state object is not mutated.
    assert state == rsp.initial_state()


# --- Gate: odom bridge (map -> odom(last accepted) x live external odom) -----
#
# An external LIO front end (e.g. GLIM) with low relative odom drift makes
# map -> odom(last accepted) x odom -> base_link(now) a far tighter reseed than
# a BBS candidate during a short dropout, and it costs zero query latency. It is
# opt-in (SupervisorParams.use_odom_bridge_candidate, default False) and must
# never change BBS-only behavior when off, must be tried before every BBS query
# when on and available, must never spend a BBS attempt, and must fall back to
# BBS after odom_bridge_max_attempts unconfirmed tries.


def run_with_bridge(
    params,
    ticks,
    *,
    requested,
    odom_bridge_available,
    candidate_score=None,
    query_latency=1,
    fitness=None,
    dt=1.0,
):
    """Like run(), but also feeds SupervisorObservation.odom_bridge_available.

    Returns 5-tuples (now, action, reason, state_name, candidate_source).
    """
    state = rsp.initial_state()
    events = []
    deliver_at = None
    last_reset_sec = None

    def value(spec, *args):
        return spec(*args) if callable(spec) else spec

    for i in range(ticks):
        now = i * dt
        req = bool(value(requested, now))
        bridge_available = bool(value(odom_bridge_available, now))
        score = None
        if deliver_at is not None and i == deliver_at:
            score = value(candidate_score, now)
            deliver_at = None
        fit = None
        if fitness is not None:
            fit = fitness(now, last_reset_sec) if callable(fitness) else fitness
        obs = rsp.SupervisorObservation(
            now,
            req,
            best_candidate_score=score,
            best_fitness=fit,
            odom_bridge_available=bridge_available,
        )
        dec = rsp.decide(params, state, obs)
        state = dec.state
        events.append((now, dec.action, dec.reason, state.name, dec.candidate_source))
        if dec.action == rsp.ACTION_QUERY:
            deliver_at = i + query_latency
        if dec.action == rsp.ACTION_PUBLISH_RESET:
            last_reset_sec = now
    return events


def test_odom_bridge_off_by_default_preserves_bbs_only_behavior():
    # use_odom_bridge_candidate defaults to False: even with a bridge candidate
    # always available, behavior must be identical to plain BBS-only.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
    )
    assert params.use_odom_bridge_candidate is False

    def fitness(now, last_reset_sec):
        if last_reset_sec is None:
            return 9.0
        return 0.4 if now - last_reset_sec >= 2.0 else 9.0

    events = run_with_bridge(
        params,
        40,
        requested=True,
        odom_bridge_available=True,
        candidate_score=0.95,
        fitness=fitness,
    )
    reasons = [r for (_, _, r, _, _) in events]
    assert "odom_bridge_reset_published" not in reasons
    assert "recovery_confirmed" in reasons
    assert all(
        cs == "bbs" for (_, a, _, _, cs) in events if a == rsp.ACTION_PUBLISH_RESET
    )


def test_odom_bridge_tried_before_bbs_query_and_never_spends_bbs_attempt():
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
        use_odom_bridge_candidate=True,
        odom_bridge_max_attempts=2,
        max_attempts=1,
    )

    def fitness(now, last_reset_sec):
        if last_reset_sec is None:
            return 9.0
        return 0.4 if now - last_reset_sec >= 2.0 else 9.0

    events = run_with_bridge(
        params, 40, requested=True, odom_bridge_available=True, fitness=fitness
    )
    reasons = [r for (_, _, r, _, _) in events]
    assert "odom_bridge_reset_published" in reasons
    assert rsp.ACTION_QUERY not in [e[1] for e in events]
    assert "recovery_confirmed" in reasons
    publish_events = [e for e in events if e[1] == rsp.ACTION_PUBLISH_RESET]
    assert len(publish_events) == 1
    assert publish_events[0][4] == "odom_bridge"
    # A BBS attempt (max_attempts=1) was never spent -- the recovery is the
    # bridge's, and max_attempts is the BBS query ceiling.
    assert events[-1][3] == rsp.STATE_STANDDOWN


def test_odom_bridge_falls_back_to_bbs_after_unconfirmed_tries():
    # Bridge is available but never recovers (fitness stays high); after
    # odom_bridge_max_attempts unconfirmed tries it must stop retrying the
    # bridge and fall back to a BBS query, which does recover.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
        use_odom_bridge_candidate=True,
        odom_bridge_max_attempts=1,
        settle_timeout_sec=3.0,
        min_seconds_between_attempts=1.0,
        max_attempts=2,
    )

    def fitness(now, last_reset_sec):
        return 9.0

    events = run_with_bridge(
        params,
        60,
        requested=True,
        odom_bridge_available=True,
        candidate_score=0.95,
        fitness=fitness,
        query_latency=1,
    )
    reasons = [r for (_, _, r, _, _) in events]
    assert "odom_bridge_unconfirmed" in reasons
    # After exactly one unconfirmed bridge try (odom_bridge_max_attempts=1) it
    # must fall back to the BBS query path.
    assert rsp.ACTION_QUERY in [e[1] for e in events]
    publish_sources = [
        cs for (_, a, _, _, cs) in events if a == rsp.ACTION_PUBLISH_RESET
    ]
    assert publish_sources[0] == "odom_bridge"
    assert "bbs" in publish_sources


def test_odom_bridge_unavailable_falls_back_to_bbs_immediately():
    # use_odom_bridge_candidate is on, but the node never has a fresh TF fix
    # (e.g. the external front end never came up): must behave like BBS-only.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
        use_odom_bridge_candidate=True,
    )

    def fitness(now, last_reset_sec):
        if last_reset_sec is None:
            return 9.0
        return 0.4 if now - last_reset_sec >= 2.0 else 9.0

    events = run_with_bridge(
        params,
        40,
        requested=True,
        odom_bridge_available=False,
        candidate_score=0.95,
        fitness=fitness,
    )
    reasons = [r for (_, _, r, _, _) in events]
    assert "odom_bridge_reset_published" not in reasons
    assert rsp.ACTION_QUERY in [e[1] for e in events]
    assert "recovery_confirmed" in reasons


def test_odom_bridge_respects_reset_spacing():
    # The bridge must not republish faster than min_seconds_between_attempts,
    # exactly like the BBS path.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
        use_odom_bridge_candidate=True,
        odom_bridge_max_attempts=5,
        settle_timeout_sec=1.0,
        min_seconds_between_attempts=6.0,
    )

    def fitness(now, last_reset_sec):
        return 9.0  # never recovers, forcing repeated bridge tries

    events = run_with_bridge(
        params, 30, requested=True, odom_bridge_available=True, fitness=fitness
    )
    reset_times_local = [e[0] for e in events if e[1] == rsp.ACTION_PUBLISH_RESET]
    for a, b in zip(reset_times_local, reset_times_local[1:]):
        assert b - a >= params.min_seconds_between_attempts


def test_odom_bridge_budget_and_exhausted_flag_reset_on_new_episode():
    # Exhausting the bridge budget in one episode must not carry over to a later,
    # unrelated episode after the request clears.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
        use_odom_bridge_candidate=True,
        odom_bridge_max_attempts=1,
        settle_timeout_sec=2.0,
        min_seconds_between_attempts=1.0,
        max_attempts=1,
    )

    state = rsp.initial_state()
    now = 0.0
    seen_bridge_exhausted_mid_episode = False
    # First episode: bridge never recovers, exhausts, falls back to BBS which is
    # never delivered a candidate (times out) -> exhausted.
    for _ in range(40):
        obs = rsp.SupervisorObservation(
            now, True, best_fitness=9.0, odom_bridge_available=True
        )
        dec = rsp.decide(params, state, obs)
        state = dec.state
        now += 1.0
        if state.odom_bridge_exhausted:
            seen_bridge_exhausted_mid_episode = True
        if state.name == rsp.STATE_EXHAUSTED:
            break
    assert state.name == rsp.STATE_EXHAUSTED
    # The bridge budget was spent and set the flag while the episode was still
    # live (falling back to BBS); reaching the terminal EXHAUSTED state clears
    # it again along with every other per-episode field (it is meaningless once
    # latched -- nothing reads it there).
    assert seen_bridge_exhausted_mid_episode is True
    assert state.odom_bridge_exhausted is False

    # Request clears -> back to idle with the bridge budget reset.
    dec = rsp.decide(
        params, state, rsp.SupervisorObservation(now, False, odom_bridge_available=True)
    )
    state = dec.state
    assert state.name == rsp.STATE_IDLE
    assert state.odom_bridge_exhausted is False
    assert state.odom_bridge_attempts == 0


# --- Gate: ranked-candidate walk (the 2026-06-15 live-run lesson) -------------
#
# A query's top candidate can be confidently wrong (BBS occupancy score does not
# separate a 190 m error from a 5 m hit). The supervisor must walk the ranked list
# from one query, using the localizer's fitness as the registration oracle, before
# spending another attempt -- and the bounds must still hold.


def run_ranked(
    params,
    ticks,
    *,
    requested,
    candidate_scores,
    recover_on_index=None,
    query_latency=1,
    dt=1.0,
):
    """Drive the policy delivering a ranked candidate list once per query.

    ``recover_on_index`` is the rank index whose published reset the localizer
    accepts (fitness drops); None means no candidate ever recovers. Fitness is high
    while any other (or no) candidate is the most recently published one.
    """
    state = rsp.initial_state()
    events = []
    deliver_at = None
    published_index = None

    for i in range(ticks):
        now = i * dt
        req = bool(requested(now)) if callable(requested) else bool(requested)
        scores = None
        if deliver_at is not None and i == deliver_at:
            scores = tuple(candidate_scores)
            deliver_at = None
        fit = None
        if published_index is not None:
            fit = 0.2 if published_index == recover_on_index else 9.0
        obs = rsp.SupervisorObservation(
            now, req, candidate_scores=scores, best_fitness=fit
        )
        dec = rsp.decide(params, state, obs)
        state = dec.state
        events.append((now, dec.action, dec.reason, state.name, dec.candidate_index))
        if dec.action == rsp.ACTION_QUERY:
            deliver_at = i + query_latency
            published_index = None
        if dec.action == rsp.ACTION_PUBLISH_RESET:
            published_index = dec.candidate_index
    return events


def published_indices(events):
    return [ci for (_, a, _, _, ci) in events if a == rsp.ACTION_PUBLISH_RESET]


def test_walk_recovers_on_lower_ranked_candidate_within_one_query():
    # Top two candidates are aliased-wrong; rank 2 is the true pose. A single query
    # (max_attempts=1) must walk 0 -> 1 -> 2 and recover, without giving up: walking
    # does not spend attempts, so the ceiling is never hit.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        settle_timeout_sec=3.0,
        max_attempts=1,
        recovery_fitness_threshold=1.5,
        enable_confirm_cross_check=False,
    )
    events = run_ranked(
        params,
        60,
        requested=True,
        candidate_scores=[0.99, 0.98, 0.97],
        recover_on_index=2,
    )
    assert published_indices(events) == [0, 1, 2]
    assert actions(events).count(rsp.ACTION_QUERY) == 1
    assert rsp.ACTION_GIVE_UP not in actions(events)
    reasons = [r for (_, _, r, _, _) in events]
    assert "next_candidate" in reasons
    assert "recovery_confirmed" in reasons
    assert events[-1][3] == rsp.STATE_STANDDOWN


def test_walk_exhausts_list_then_respects_max_attempts():
    # No candidate ever recovers. Each query walks its whole list (2 candidates),
    # then a fresh query costs one attempt. The reset count must stay bounded by
    # max_attempts * list_length, and it must give up -- never loop forever.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        settle_timeout_sec=3.0,
        min_seconds_between_attempts=2.0,
        max_attempts=2,
    )
    events = run_ranked(
        params,
        300,
        requested=True,
        candidate_scores=[0.99, 0.98],
        recover_on_index=None,
    )
    assert actions(events).count(rsp.ACTION_QUERY) <= params.max_attempts
    # Two candidates walked per query, at most max_attempts queries.
    assert len(reset_times(events)) <= params.max_attempts * 2
    assert rsp.ACTION_GIVE_UP in actions(events)
    assert events[-1][3] == rsp.STATE_EXHAUSTED


def test_walk_stops_at_min_candidate_score_floor():
    # Rank 0 is strong, rank 1 is below the score floor: the walk must not publish
    # the sub-floor candidate even though the list has more entries.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        settle_timeout_sec=3.0,
        max_attempts=1,
    )
    events = run_ranked(
        params, 60, requested=True, candidate_scores=[0.99, 0.4], recover_on_index=None
    )
    # Only the top candidate is ever published; index 1 (score 0.4) is never tried.
    assert published_indices(events) == [0]
    assert rsp.ACTION_GIVE_UP in actions(events)


def test_walk_is_bounded_by_max_walk_candidates():
    # A stale query returns a long ranked list none of whose poses lock. The walk
    # must stop after max_walk_candidates instead of burning settle_timeout_sec on
    # all 16 -- past the top few occupancy maxima a fresh query is the better spend.
    # With max_attempts=1 (a single query) exactly max_walk_candidates resets fire.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        settle_timeout_sec=3.0,
        max_attempts=1,
        max_walk_candidates=4,
    )
    events = run_ranked(
        params, 120, requested=True, candidate_scores=[0.99] * 16, recover_on_index=None
    )
    assert published_indices(events) == [0, 1, 2, 3]
    assert actions(events).count(rsp.ACTION_QUERY) == 1
    assert rsp.ACTION_GIVE_UP in actions(events)
    assert events[-1][3] == rsp.STATE_EXHAUSTED


def test_an_answer_too_old_to_replay_is_queried_again_instead_of_walked():
    # Each settle takes 3 s: the second candidate is published 4 s after the query,
    # inside a 5 s answer age, the third would be 7 s after it. With the age limit the
    # supervisor queries again instead (spending an attempt), as it would after the
    # whole list; without it the walk goes on.
    def run(max_age):
        params = rsp.SupervisorParams(
            request_debounce_sec=1.0,
            min_candidate_score=0.6,
            settle_timeout_sec=3.0,
            min_seconds_between_attempts=2.0,
            max_attempts=2,
            max_walk_answer_age_sec=max_age,
        )
        return run_ranked(
            params,
            60,
            requested=True,
            candidate_scores=[0.99] * 4,
            recover_on_index=None,
        )

    walked = run(0.0)
    assert published_indices(walked)[:4] == [0, 1, 2, 3]
    limited = run(5.0)
    reasons = [r for (_, _, r, _, _) in limited]
    assert "stale_answer_requery" in reasons
    assert published_indices(limited) == [0, 1, 0, 1]
    assert actions(limited).count(rsp.ACTION_QUERY) == 2
    assert limited[-1][3] == rsp.STATE_EXHAUSTED


def test_high_max_walk_candidates_restores_full_list_walk():
    # Raising the cap restores walking the entire ranked list: the true pose at
    # rank 5 (beyond the default cap of 4) is reached and recovers only because the
    # cap is lifted -- proving the cap is what gates the deeper walk.
    params = rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_candidate_score=0.6,
        settle_timeout_sec=3.0,
        max_attempts=1,
        max_walk_candidates=999,
        enable_confirm_cross_check=False,
    )
    events = run_ranked(
        params, 120, requested=True, candidate_scores=[0.99] * 6, recover_on_index=5
    )
    assert published_indices(events) == [0, 1, 2, 3, 4, 5]
    assert events[-1][3] == rsp.STATE_STANDDOWN


# --- seed motion compensation --------------------------------------------------
#
# The query->publish latency is the decisive G3 live blocker: a correct rank-1 fix
# goes stale because the vehicle drives on while the BBS query runs. These tests
# pin the forward-compensation helpers that push a seed ahead by the measured
# latency, and -- crucially -- that a bad/implausible estimate is always a no-op so
# compensation can never *worsen* a publish.


def test_seed_velocity_from_consecutive_fixes():
    # Two fixes 10 m apart in x over 5 s -> 2 m/s east.
    v = rsp.estimate_seed_velocity(
        (0.0, 0.0), 100.0, (10.0, 0.0), 105.0, max_speed_mps=30.0
    )
    assert v.valid
    assert abs(v.vx - 2.0) < 1e-9
    assert abs(v.vy - 0.0) < 1e-9


def test_seed_velocity_rejects_within_query_walk():
    # Same query (issue times within min_dt) -> not a motion sample, invalid.
    v = rsp.estimate_seed_velocity(
        (0.0, 0.0), 100.0, (50.0, 0.0), 100.1, max_speed_mps=30.0
    )
    assert not v.valid


def test_seed_velocity_rejects_implausible_speed():
    # A perceptual-aliasing wrong candidate jumps 200 m in 2 s = 100 m/s -> rejected,
    # so a wrong/right fix pair never drives compensation.
    v = rsp.estimate_seed_velocity(
        (0.0, 0.0), 100.0, (200.0, 0.0), 102.0, max_speed_mps=30.0
    )
    assert not v.valid


def test_forward_compensate_pushes_seed_ahead_by_latency():
    v = rsp.SeedVelocity(vx=2.0, vy=1.0, valid=True)
    # 8 s of query latency at (2, 1) m/s -> +16 m east, +8 m north.
    x, y = rsp.forward_compensate_xy(
        (100.0, 50.0), v, latency_sec=8.0, max_latency_sec=30.0
    )
    assert abs(x - 116.0) < 1e-9
    assert abs(y - 58.0) < 1e-9


def test_forward_compensate_clamps_latency():
    v = rsp.SeedVelocity(vx=2.0, vy=0.0, valid=True)
    # A 100 s query is clamped to max_latency_sec (30 s) -> +60 m, not +200 m.
    x, _ = rsp.forward_compensate_xy(
        (0.0, 0.0), v, latency_sec=100.0, max_latency_sec=30.0
    )
    assert abs(x - 60.0) < 1e-9


def test_forward_compensate_invalid_velocity_is_noop():
    # An invalid estimate must never move the seed -- compensation cannot worsen a
    # publish, it can only help when the estimate is trustworthy.
    x, y = rsp.forward_compensate_xy(
        (7.0, 3.0), rsp.SeedVelocity(), latency_sec=10.0, max_latency_sec=30.0
    )
    assert (x, y) == (7.0, 3.0)


def test_trusted_velocity_tracker_from_two_trusted_samples():
    tracker = rsp.TrustedSeedVelocityTracker(max_speed_mps=30.0)
    tracker.observe(0.0, 0.0, 100.0, trusted=True)
    tracker.observe(10.0, 0.0, 105.0, trusted=True)
    v = tracker.velocity_at(105.0, max_age_sec=60.0)
    assert v.valid
    assert abs(v.vx - 2.0) < 1e-9
    assert abs(v.vy - 0.0) < 1e-9


def test_trusted_velocity_tracker_untrusted_gap_prevents_pairing():
    tracker = rsp.TrustedSeedVelocityTracker(max_speed_mps=30.0)
    tracker.observe(0.0, 0.0, 100.0, trusted=True)
    tracker.observe(10.0, 0.0, 105.0, trusted=True)
    v_before = tracker.velocity_at(105.0, max_age_sec=60.0)
    assert v_before.valid
    assert abs(v_before.vx - 2.0) < 1e-9
    tracker.observe(20.0, 0.0, 110.0, trusted=False)
    tracker.observe(100.0, 0.0, 120.0, trusted=True)
    v_mid = tracker.velocity_at(120.0, max_age_sec=60.0)
    assert v_mid.valid
    assert abs(v_mid.vx - v_before.vx) < 1e-9
    tracker.observe(200.0, 0.0, 121.0, trusted=True)
    v_after = tracker.velocity_at(121.0, max_age_sec=60.0)
    assert v_after.valid
    assert abs(v_after.vx - v_before.vx) < 1e-9


def test_trusted_velocity_tracker_rejects_stale_velocity():
    tracker = rsp.TrustedSeedVelocityTracker(max_speed_mps=30.0)
    tracker.observe(0.0, 0.0, 100.0, trusted=True)
    tracker.observe(10.0, 0.0, 105.0, trusted=True)
    assert tracker.velocity_at(160.0, max_age_sec=60.0).valid
    assert not tracker.velocity_at(166.0, max_age_sec=60.0).valid
    reason = tracker.velocity_rejection_reason(166.0, max_age_sec=60.0)
    assert reason is not None
    assert "stale trusted velocity" in reason


def test_trusted_velocity_tracker_rejects_implausible_speed_update():
    tracker = rsp.TrustedSeedVelocityTracker(max_speed_mps=5.0)
    tracker.observe(0.0, 0.0, 100.0, trusted=True)
    tracker.observe(10.0, 0.0, 105.0, trusted=True)
    v_good = tracker.velocity_at(105.0, max_age_sec=60.0)
    assert v_good.valid
    assert abs(v_good.vx - 2.0) < 1e-9
    tracker.observe(200.0, 0.0, 107.0, trusted=True)
    v_after = tracker.velocity_at(107.0, max_age_sec=60.0)
    assert v_after.valid
    assert abs(v_after.vx - v_good.vx) < 1e-9
    assert abs(v_after.vy - v_good.vy) < 1e-9


# --- Gate: post-confirm G2 cross-check (alias rejection) ---------------------


def test_settling_confirm_with_cross_check_issues_verify_query():
    params = rsp.SupervisorParams(
        recovery_confirmation_samples=2,
        enable_confirm_cross_check=True,
    )
    state = rsp.SupervisorState(
        name=rsp.STATE_SETTLING,
        attempts=1,
        last_reset_sec=100.0,
        recovery_evidence_count=1,
        candidate_scores=(0.9,),
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            best_fitness=0.4,
            fitness_observed_sec=101.0,
        ),
    )
    assert dec.action == rsp.ACTION_QUERY
    assert dec.reason == "confirm_cross_check_query"
    assert dec.state.name == rsp.STATE_VERIFYING
    assert dec.state.attempts == 1
    assert dec.state.query_issued_sec == 101.0


def test_settling_confirm_without_cross_check_stands_down():
    params = rsp.SupervisorParams(
        recovery_confirmation_samples=2,
        enable_confirm_cross_check=False,
    )
    state = rsp.SupervisorState(
        name=rsp.STATE_SETTLING,
        attempts=1,
        last_reset_sec=100.0,
        recovery_evidence_count=1,
        candidate_scores=(0.9,),
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            best_fitness=0.4,
            fitness_observed_sec=101.0,
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "recovery_confirmed"
    assert dec.state.name == rsp.STATE_STANDDOWN
    assert dec.state.attempts == 0


def _verifying_state(**kwargs):
    defaults = {
        "name": rsp.STATE_VERIFYING,
        "attempts": 1,
        "query_issued_sec": 100.0,
    }
    defaults.update(kwargs)
    return rsp.SupervisorState(**defaults)


@pytest.mark.parametrize("light", [False, True])
@pytest.mark.parametrize("scores", [(), (0.9,)])
def test_a_check_without_an_answer_does_not_confirm(scores, light):
    dec = rsp.decide(
        rsp.SupervisorParams(),
        _verifying_state(last_reset_sec=95.0),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=False,
            candidate_scores=scores,
            cross_check_mismatch_m=None,
            cross_check_light=light,
        ),
    )
    assert dec.reason == (
        "cross_check_full_query" if light else "cross_check_no_answer"
    )
    assert rsp.reset_verification(dec.state)[0] is False


def _run_unanswered_checks(answer, seconds, **state):
    """A tracking localizer whose checks get ``answer`` (None: no reply at all)."""
    params = rsp.SupervisorParams(query_timeout_sec=10.0, max_attempts=3)
    state = _verifying_state(query_issued_sec=100.0, last_reset_sec=95.0, **state)
    asked, now, reply = [], 100.0, answer
    while now < 100.0 + seconds:
        now += 0.5
        dec = rsp.decide(
            params,
            state,
            rsp.SupervisorObservation(
                now_sec=now,
                reinitialization_requested=False,
                candidate_scores=reply,
                stable_tracking=True,
            ),
        )
        state, reply = dec.state, None
        assert rsp.reset_verification(state)[0] is False, (now, dec.reason)
        assert dec.action in (rsp.ACTION_NONE, rsp.ACTION_QUERY), (now, dec.reason)
        if dec.action == rsp.ACTION_QUERY:
            asked.append(now)
            reply = answer
    return params, state, asked, now


@pytest.mark.parametrize("answer", [(), None])
@pytest.mark.parametrize("attempts", [1, 3])
def test_unanswered_checks_repeat_until_g2_answers(answer, attempts):
    params, state, asked, now = _run_unanswered_checks(answer, 300.0, attempts=attempts)
    assert len(asked) >= 10
    gaps = [b - a for a, b in zip(asked, asked[1:])]
    assert min(gaps) >= params.min_seconds_between_attempts
    assert state.attempts == attempts

    while state.name != rsp.STATE_VERIFYING:
        now += 0.5
        obs = rsp.SupervisorObservation(now_sec=now, reinitialization_requested=False)
        state = rsp.decide(params, state, obs).state
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=now + 0.5,
            reinitialization_requested=False,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=0.4,
        ),
    )
    assert dec.reason == "recovery_confirmed"
    assert rsp.reset_verification(dec.state)[0] is True


def test_an_unanswered_check_of_a_lost_localizer_searches_again():
    params = rsp.SupervisorParams(max_attempts=3)
    state = _verifying_state(attempts=1, last_reset_sec=95.0)
    reasons = []
    for i in range(20):
        dec = rsp.decide(
            params,
            state,
            rsp.SupervisorObservation(
                now_sec=101.0 + 0.5 * i,
                reinitialization_requested=True,
                candidate_scores=() if i == 0 else None,
            ),
        )
        state = dec.state
        reasons.append(dec.reason)
        assert rsp.reset_verification(state)[0] is False
    assert reasons[0] == "cross_check_no_answer"
    assert "query_issued" in reasons
    assert "self_clear_cross_check_query" not in reasons


def test_verifying_mismatch_within_threshold_confirms():
    params = rsp.SupervisorParams(cross_check_mismatch_m=5.0)
    dec = rsp.decide(
        params,
        _verifying_state(),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=2.0,
        ),
    )
    assert dec.reason == "recovery_confirmed"
    assert dec.state.name == rsp.STATE_STANDDOWN


def test_verifying_mismatch_reseeds_from_verify_fix():
    params = rsp.SupervisorParams(cross_check_mismatch_m=5.0, max_attempts=3)
    dec = rsp.decide(
        params,
        _verifying_state(attempts=1),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=12.0,
        ),
    )
    # The verify reply is the freshest trustworthy fix: publish it immediately
    # instead of burning a cooldown + re-query on more staleness.
    assert dec.action == rsp.ACTION_PUBLISH_RESET
    assert dec.reason == "cross_check_reseed"
    assert dec.state.name == rsp.STATE_SETTLING
    assert dec.state.candidate_scores == (0.9,)
    assert dec.state.attempts == 2  # the reseed publish pays a fresh attempt


def test_verifying_mismatch_weak_verify_fix_cooldown():
    params = rsp.SupervisorParams(
        cross_check_mismatch_m=5.0, max_attempts=3, min_candidate_score=0.6
    )
    dec = rsp.decide(
        params,
        _verifying_state(attempts=1),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.3,),
            cross_check_mismatch_m=12.0,
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "cross_check_mismatch"
    assert dec.state.name == rsp.STATE_COOLDOWN
    # The reset under verification already paid its attempt at publish time;
    # the mismatch detection must not charge a second one.
    assert dec.state.attempts == 1


def _ambiguous_answer(now_sec, **kwargs):
    fields = {
        "now_sec": now_sec,
        "reinitialization_requested": False,
        "candidate_scores": (0.0, 0.0),
        "cross_check_mismatch_m": 40.0,
        "stable_tracking": True,
    }
    fields.update(kwargs)
    return rsp.SupervisorObservation(**fields)


def test_verifying_ambiguous_answer_repeats_the_check_and_keeps_the_reset():
    params = rsp.SupervisorParams(cross_check_ambiguous_retries=2, max_attempts=3)
    state = _verifying_state(attempts=1, last_reset_sec=95.0)
    for retry in (1, 2):
        dec = rsp.decide(params, state, _ambiguous_answer(100.0 + 10.0 * retry))
        assert dec.action == rsp.ACTION_QUERY
        assert dec.reason == "cross_check_retry_query"
        state = dec.state
        assert state.name == rsp.STATE_VERIFYING
        assert state.cross_check_retries == retry
        assert state.query_issued_sec == 100.0 + 10.0 * retry
        assert state.attempts == 1  # no reset was published
        # The robot stays held: nothing confirmed the reset yet.
        assert not rsp.reset_verification(state)[0]

    # An answer near the localizer's pose confirms after a repeat.
    near = _ambiguous_answer(125.0, candidate_scores=(0.9,), cross_check_mismatch_m=1.0)
    dec = rsp.decide(params, state, near)
    assert dec.reason == "recovery_confirmed"
    assert dec.state.cross_check_retries == 0

    # The repeats are bounded: then the episode resumes as it does without them, and
    # the next reset gets its own.
    dec = rsp.decide(params, state, _ambiguous_answer(130.0))
    assert dec.reason == "cross_check_mismatch"
    assert dec.state.name == rsp.STATE_COOLDOWN
    assert dec.state.cross_check_retries == 0


def test_verifying_repeats_the_check_only_when_nothing_speaks_against_the_reset():
    params = rsp.SupervisorParams(cross_check_ambiguous_retries=2, max_attempts=3)
    state = _verifying_state(attempts=1, last_reset_sec=95.0)
    cases = (
        # A distinct answer somewhere else is a mismatch, not an ambiguity.
        ({"candidate_scores": (0.9,)}, "cross_check_reseed"),
        ({"reinitialization_requested": True}, "cross_check_mismatch"),
        ({"stable_tracking": False}, "cross_check_mismatch"),
        ({"stable_tracking": None}, "cross_check_mismatch"),
        ({"inputs_healthy": False}, "cross_check_mismatch"),
    )
    for change, reason in cases:
        dec = rsp.decide(params, state, _ambiguous_answer(110.0, **change))
        assert dec.reason == reason, change
    # Off by default.
    dec = rsp.decide(
        rsp.SupervisorParams(max_attempts=3), state, _ambiguous_answer(110.0)
    )
    assert dec.reason == "cross_check_mismatch"


def test_verifying_mismatch_at_max_attempts_exhausted():
    params = rsp.SupervisorParams(cross_check_mismatch_m=5.0, max_attempts=3)
    dec = rsp.decide(
        params,
        _verifying_state(attempts=3),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=12.0,
        ),
    )
    assert dec.action == rsp.ACTION_GIVE_UP
    assert dec.reason == "recovery_failed_exhausted"
    assert dec.state.name == rsp.STATE_EXHAUSTED
    assert dec.state.attempts == 3


def test_verifying_timeout_does_not_confirm():
    params = rsp.SupervisorParams(query_timeout_sec=10.0)
    dec = rsp.decide(
        params,
        _verifying_state(query_issued_sec=100.0, last_reset_sec=95.0, attempts=2),
        rsp.SupervisorObservation(
            now_sec=110.0,
            reinitialization_requested=True,
        ),
    )
    assert dec.reason == "cross_check_timeout"
    assert dec.state.name == rsp.STATE_COOLDOWN
    assert dec.state.attempts == 2
    assert rsp.reset_verification(dec.state)[0] is False


def test_verifying_ignores_reinitialization_cleared():
    params = rsp.SupervisorParams()
    dec = rsp.decide(
        params,
        _verifying_state(query_issued_sec=100.0),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=False,
        ),
    )
    assert dec.reason == "verifying"
    assert dec.state.name == rsp.STATE_VERIFYING


# --- Gate: self-clear cross-check (localizer de-assert without confirm) ------


def test_cooldown_self_clear_cross_check_on_request_deassert():
    params = rsp.SupervisorParams(
        enable_confirm_cross_check=True,
        min_seconds_between_attempts=5.0,
    )
    state = rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN,
        attempts=1,
        last_reset_sec=90.0,
        cooldown_since_sec=100.0,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=106.0,
            reinitialization_requested=False,
        ),
    )
    assert dec.action == rsp.ACTION_QUERY
    assert dec.reason == "self_clear_cross_check_query"
    assert dec.state.name == rsp.STATE_VERIFYING
    assert dec.state.query_issued_sec == 106.0
    assert dec.state.alias_confirmed is False


def test_cooldown_request_deassert_without_reset_goes_idle():
    params = rsp.SupervisorParams(enable_confirm_cross_check=True)
    state = rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN,
        attempts=1,
        last_reset_sec=None,
        cooldown_since_sec=100.0,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=106.0,
            reinitialization_requested=False,
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "request_cleared"
    assert dec.state.name == rsp.STATE_IDLE
    assert dec.state.attempts == 0
    assert dec.state.alias_confirmed is False


def test_cooldown_request_deassert_alias_confirmed_stays_in_episode():
    params = rsp.SupervisorParams(
        enable_confirm_cross_check=True,
        min_seconds_between_attempts=5.0,
    )
    state = rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN,
        attempts=2,
        last_reset_sec=90.0,
        cooldown_since_sec=100.0,
        alias_confirmed=True,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=106.0,
            reinitialization_requested=False,
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "cooldown_elapsed"
    assert dec.state.name == rsp.STATE_AWAIT_QUERY
    assert dec.state.alias_confirmed is True


def test_await_query_alias_confirmed_still_issues_query():
    params = rsp.SupervisorParams()
    state = rsp.SupervisorState(
        name=rsp.STATE_AWAIT_QUERY,
        attempts=1,
        alias_confirmed=True,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=10.0,
            reinitialization_requested=False,
        ),
    )
    assert dec.action == rsp.ACTION_QUERY
    assert dec.reason == "query_issued"
    assert dec.state.name == rsp.STATE_AWAIT_CANDIDATES


def test_verifying_mismatch_above_threshold_sets_alias_confirmed():
    params = rsp.SupervisorParams(cross_check_mismatch_m=5.0, max_attempts=3)
    dec = rsp.decide(
        params,
        _verifying_state(attempts=1),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=12.0,
        ),
    )
    assert dec.reason == "cross_check_reseed"
    assert dec.state.name == rsp.STATE_SETTLING
    assert dec.state.alias_confirmed is True


def test_verifying_mismatch_within_threshold_clears_alias_confirmed():
    params = rsp.SupervisorParams(cross_check_mismatch_m=5.0)
    dec = rsp.decide(
        params,
        _verifying_state(alias_confirmed=True),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=2.0,
        ),
    )
    assert dec.reason == "recovery_confirmed"
    assert dec.state.name == rsp.STATE_STANDDOWN
    assert dec.state.alias_confirmed is False


def test_cooldown_request_deassert_cross_check_disabled_goes_idle():
    params = rsp.SupervisorParams(enable_confirm_cross_check=False)
    state = rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN,
        attempts=1,
        last_reset_sec=90.0,
        cooldown_since_sec=100.0,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=106.0,
            reinitialization_requested=False,
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "request_cleared"
    assert dec.state.name == rsp.STATE_IDLE


# --- Gate: an /initialpose the supervisor did not publish ends the episode ----
#
# Boreas soak gl3_fast_b, lap 3 -> 4 (and gl3_fast_comp, lap 1 -> 2): the
# supervisor's reset 96 s into lap 3 cleared the request but never settled
# (recovery_unconfirmed). Before the cooldown ended, the soak gave the localizer
# its ground-truth pose for the next lap, as an operator would. The supervisor
# did not see that reset: its self-clear check queried a scan from before it,
# found no localizer pose near that stamp (mismatch inf) on an answer withheld
# as ambiguous, set alias_confirmed, kept querying a localizer tracking at
# fitness 1.1 with no request, and 28 s into the lap published an answer 2.5 s
# stale that put the localizer 12.6 m behind the vehicle.


def _unconfirmed_cooldown_state():
    return rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN,
        attempts=1,
        last_reset_sec=90.0,
        cooldown_since_sec=100.0,
    )


def test_external_reset_ends_episode_before_self_clear_check():
    params = rsp.SupervisorParams()
    state = _unconfirmed_cooldown_state()
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=103.0, reinitialization_requested=False, external_reset=True
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "external_reset"
    assert dec.state.name == rsp.STATE_IDLE
    assert dec.state.alias_confirmed is False
    assert dec.state.attempts == 0
    # The supervisor's own spacing stays anchored on its last reset.
    assert dec.state.last_reset_sec == 90.0

    # The localizer tracks after the operator's reset and requests nothing:
    # no check query, no reset, whatever stale answers would say.
    state = dec.state
    for i in range(120):
        now = 104.0 + 0.5 * i
        dec = rsp.decide(
            params,
            state,
            rsp.SupervisorObservation(
                now_sec=now,
                reinitialization_requested=False,
                candidate_scores=(0.0, 0.0) if i % 10 == 0 else None,
                cross_check_mismatch_m=math.inf if i % 10 == 0 else None,
                best_fitness=1.1,
                fitness_observed_sec=now,
                stable_tracking=True,
            ),
        )
        state = dec.state
        assert dec.action == rsp.ACTION_NONE, (now, dec.reason)
        assert state.name == rsp.STATE_IDLE
        assert state.alias_confirmed is False


def test_external_reset_abandons_an_in_flight_check():
    # gl3_fast_comp: the self-clear check was issued 0.2 s before the lap-start
    # reset; its answer, on a scan from before that reset, must not resume the
    # episode.
    params = rsp.SupervisorParams()
    dec = rsp.decide(
        params,
        _verifying_state(attempts=1, last_reset_sec=90.0),
        rsp.SupervisorObservation(
            now_sec=100.5, reinitialization_requested=False, external_reset=True
        ),
    )
    assert dec.reason == "external_reset"
    assert dec.state.name == rsp.STATE_IDLE
    dec = rsp.decide(
        params,
        dec.state,
        rsp.SupervisorObservation(
            now_sec=103.0,
            reinitialization_requested=False,
            candidate_scores=(0.0, 0.0, 0.0),
            cross_check_mismatch_m=math.inf,
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.state.name == rsp.STATE_IDLE
    assert dec.state.alias_confirmed is False


def test_external_reset_ends_every_active_episode_state():
    params = rsp.SupervisorParams()
    for name in (
        rsp.STATE_AWAIT_QUERY,
        rsp.STATE_AWAIT_CANDIDATES,
        rsp.STATE_SETTLING,
        rsp.STATE_VERIFYING,
        rsp.STATE_COOLDOWN,
    ):
        state = rsp.SupervisorState(
            name=name,
            attempts=2,
            request_since_sec=50.0,
            query_issued_sec=99.0,
            last_reset_sec=90.0,
            cooldown_since_sec=95.0,
            candidate_scores=(0.9, 0.8),
            candidate_index=1,
            recovery_evidence_count=2,
            alias_confirmed=True,
        )
        dec = rsp.decide(
            params,
            state,
            rsp.SupervisorObservation(
                now_sec=100.0, reinitialization_requested=False, external_reset=True
            ),
        )
        assert dec.action == rsp.ACTION_NONE, name
        assert dec.reason == "external_reset", name
        assert dec.state.name == rsp.STATE_IDLE, name
        assert dec.state.alias_confirmed is False, name
        assert dec.state.candidate_scores == (), name
        assert dec.state.query_issued_sec is None, name
        assert dec.state.recovery_evidence_count == 0, name


def test_request_still_raised_after_external_reset_debounces_a_new_episode():
    params = rsp.SupervisorParams(request_debounce_sec=1.0)
    state = rsp.SupervisorState(
        name=rsp.STATE_AWAIT_CANDIDATES,
        attempts=1,
        request_since_sec=50.0,
        query_issued_sec=99.0,
        last_reset_sec=90.0,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=100.0, reinitialization_requested=True, external_reset=True
        ),
    )
    assert dec.state.name == rsp.STATE_IDLE
    dec = rsp.decide(
        params,
        dec.state,
        rsp.SupervisorObservation(now_sec=100.5, reinitialization_requested=True),
    )
    assert dec.reason == "request_debouncing"
    dec = rsp.decide(
        params,
        dec.state,
        rsp.SupervisorObservation(now_sec=101.5, reinitialization_requested=True),
    )
    assert dec.reason == "request_armed"


def test_external_reset_leaves_latched_outcomes_to_the_request_edge():
    params = rsp.SupervisorParams()
    for name in (rsp.STATE_STANDDOWN, rsp.STATE_EXHAUSTED):
        state = rsp.SupervisorState(name=name, attempts=3, request_since_sec=50.0)
        dec = rsp.decide(
            params,
            state,
            rsp.SupervisorObservation(
                now_sec=100.0, reinitialization_requested=True, external_reset=True
            ),
        )
        assert dec.state.name == name
        assert dec.action == rsp.ACTION_NONE


def test_alias_check_still_resumes_episode_while_localizer_reports_tracking():
    # Without an external reset, the cross-check keeps its purpose: a localizer
    # that settled on an aliased place reports stable tracking and no request,
    # and only the global fix shows it is elsewhere.
    params = rsp.SupervisorParams(cross_check_mismatch_m=5.0)
    dec = rsp.decide(
        params,
        _verifying_state(attempts=1, last_reset_sec=90.0),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=False,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=25.0,
            best_fitness=1.1,
            fitness_observed_sec=101.0,
            stable_tracking=True,
        ),
    )
    assert dec.action == rsp.ACTION_PUBLISH_RESET
    assert dec.reason == "cross_check_reseed"
    assert dec.state.alias_confirmed is True


if __name__ == "__main__":
    import pytest

    raise SystemExit(pytest.main([__file__, "-v"]))


def test_sim_fix_velocity_from_consecutive_fixes():
    # Two fixes 10 m apart in x over 5 s on the bag clock -> 2 m/s east.
    v = rsp.estimate_sim_fix_velocity(
        (0.0, 0.0), 100.0, (10.0, 0.0), 105.0, max_speed_mps=30.0
    )
    assert v.valid
    assert abs(v.vx - 2.0) < 1e-9
    assert abs(v.vy - 0.0) < 1e-9


def test_sim_fix_velocity_rejects_short_or_long_dt():
    short = rsp.estimate_sim_fix_velocity(
        (0.0, 0.0), 100.0, (10.0, 0.0), 101.0, max_speed_mps=30.0
    )
    assert not short.valid
    long = rsp.estimate_sim_fix_velocity(
        (0.0, 0.0), 100.0, (10.0, 0.0), 161.0, max_speed_mps=30.0
    )
    assert not long.valid


def test_sim_fix_velocity_rejects_implausible_speed():
    v = rsp.estimate_sim_fix_velocity(
        (0.0, 0.0), 100.0, (200.0, 0.0), 105.0, max_speed_mps=30.0
    )
    assert not v.valid


def test_sim_fix_pose_delta_clamps_staleness():
    v = rsp.SeedVelocity(vx=2.0, vy=1.0, valid=True)
    delta = rsp.estimate_pose_delta_from_sim_fix(
        v, fix_scan_stamp_sec=100.0, last_sim_stamp_sec=138.0, max_latency_sec=30.0
    )
    assert delta is not None
    dx, dy, speed, staleness = delta
    assert abs(staleness - 30.0) < 1e-9
    assert abs(speed - 2.236067977) < 1e-6
    assert abs(dx - 60.0) < 1e-9
    assert abs(dy - 30.0) < 1e-9


def test_sim_fix_pose_delta_none_when_staleness_nonpositive():
    v = rsp.SeedVelocity(vx=2.0, vy=0.0, valid=True)
    assert (
        rsp.estimate_pose_delta_from_sim_fix(
            v, fix_scan_stamp_sec=100.0, last_sim_stamp_sec=100.0, max_latency_sec=30.0
        )
        is None
    )
    assert (
        rsp.estimate_pose_delta_from_sim_fix(
            v, fix_scan_stamp_sec=100.0, last_sim_stamp_sec=None, max_latency_sec=30.0
        )
        is None
    )


def test_trusted_velocity_tracker_high_rate_stream_still_estimates():
    # Poses arrive faster than the 0.5 s pair floor (e.g. 4 Hz wall in a replay).
    # The anchor must be held across sub-floor samples -- advancing it every
    # message would make every pair sub-floor and the tracker permanently invalid.
    tracker = rsp.TrustedSeedVelocityTracker(max_speed_mps=30.0)
    for i in range(9):  # 0.25 s apart, 1.0 m/s in +x
        tracker.observe(0.25 * i, 0.0, 100.0 + 0.25 * i, trusted=True)
    v = tracker.velocity_at(102.0, max_age_sec=60.0)
    assert v.valid
    assert abs(v.vx - 1.0) < 1e-9
    assert abs(v.vy - 0.0) < 1e-9


# --- Gate: an input fault (LiDAR dropout) never spends the attempt budget -----


def _dropout_params(**overrides):
    fields = {
        "request_debounce_sec": 1.0,
        "max_attempts": 1,
        "settle_timeout_sec": 4.0,
        "min_seconds_between_attempts": 1.0,
        "enable_confirm_cross_check": False,
    }
    fields.update(overrides)
    return rsp.SupervisorParams(**fields)


def _dropout(start, end):
    return lambda now: not (start <= now < end)


def _fitness_after(start, end, good_after):
    """Bad fitness, none during the dropout, good from ``good_after``."""

    def fitness(now, _last_reset_sec):
        if start <= now < end:
            return None
        return 0.4 if now >= good_after else 9.0

    return fitness


def test_dropout_while_settling_without_health_spends_the_budget():
    # The failure being fixed: with no health input, the settle clock runs
    # through a LiDAR dropout and the only attempt is charged to it.
    # Timeline: armed at 1, query at 2, reset at 3, LiDAR gone 4..30.
    events = run(
        _dropout_params(),
        40,
        requested=True,
        candidate_score=0.95,
        fitness=_fitness_after(4, 30, 31),
    )
    reasons = [e[2] for e in events]
    assert "recovery_failed_exhausted" in reasons
    assert reasons.index("recovery_failed_exhausted") < 30


def test_dropout_while_settling_holds_and_recovers_afterwards():
    events = run(
        _dropout_params(),
        45,
        requested=True,
        candidate_score=0.95,
        fitness=_fitness_after(4, 30, 31),
        inputs_healthy=_dropout(4, 30),
    )
    reasons = [e[2] for e in events]
    assert "recovery_failed_exhausted" not in reasons
    assert rsp.ACTION_GIVE_UP not in actions(events)
    assert all(r == "inputs_unhealthy_hold" for r in reasons[4:30])
    assert "recovery_confirmed" in reasons
    assert len(reset_times(events)) == 1


def test_held_settle_gets_the_held_time_back():
    # Reset at 3, settle 4 s: times out at 7 without a hold. Held 5..9 (4 s),
    # so the unconfirmed reset is only given up at 11.
    events = run(
        _dropout_params(),
        20,
        requested=True,
        candidate_score=0.95,
        fitness=9.0,
        inputs_healthy=_dropout(5, 9),
    )
    give_up = [e[0] for e in events if e[2] == "recovery_failed_exhausted"]
    assert give_up == [11.0]


def test_no_query_while_inputs_are_unhealthy():
    events = run(
        _dropout_params(max_attempts=3),
        30,
        requested=True,
        candidate_score=0.95,
        fitness=9.0,
        inputs_healthy=lambda now: now >= 20,
    )
    queries = [e[0] for e in events if e[1] == rsp.ACTION_QUERY]
    assert queries and queries[0] == 20.0
    assert all(e[2] == "inputs_unhealthy_hold" for e in events[2:20])


def test_request_clearing_during_a_hold_returns_to_idle():
    events = run(
        _dropout_params(),
        10,
        requested=lambda now: now < 5,
        candidate_score=0.95,
        inputs_healthy=False,
    )
    assert rsp.ACTION_QUERY not in actions(events)
    assert events[-1][3] == rsp.STATE_IDLE


def test_cooldown_does_not_requery_during_a_hold():
    # A weak reply sends the episode to cooldown; the re-query waits for inputs.
    events = run(
        _dropout_params(max_attempts=3),
        30,
        requested=True,
        candidate_score=0.1,
        inputs_healthy=_dropout(4, 20),
    )
    queries = [e[0] for e in events if e[1] == rsp.ACTION_QUERY]
    assert queries[0] == 2.0
    assert all(t >= 20 for t in queries[1:])
    assert len(queries) > 1


def test_unknown_input_health_keeps_the_previous_behavior():
    params = _dropout_params(max_attempts=2)
    base = run(params, 30, requested=True, candidate_score=0.95, fitness=9.0)
    unknown = run(
        params,
        30,
        requested=True,
        candidate_score=0.95,
        fitness=9.0,
        inputs_healthy=None,
    )
    healthy = run(
        params,
        30,
        requested=True,
        candidate_score=0.95,
        fitness=9.0,
        inputs_healthy=True,
    )
    assert base == unknown == healthy


# --- Gate: a recovery during the last attempt ends the episode, not a give-up ---


def _last_attempt_params():
    return rsp.SupervisorParams(
        request_debounce_sec=1.0,
        min_seconds_between_attempts=5.0,
        max_attempts=2,
        min_candidate_score=0.6,
        enable_confirm_cross_check=True,
    )


def test_recovery_during_the_last_cooldown_returns_to_idle_instead_of_giving_up():
    # The crowd-replay race: the last query's weak reply sends the episode to
    # cooldown, the localizer recovers meanwhile, and the cooldown used to end in
    # attempts_exhausted before it looked at the request.
    params = _last_attempt_params()
    stuck = run(params, 40, requested=True, candidate_score=0.1, query_latency=3)
    assert rsp.ACTION_GIVE_UP in actions(stuck)
    last_query = [e[0] for e in stuck if e[1] == rsp.ACTION_QUERY][-1]
    give_up = next(e[0] for e in stuck if e[1] == rsp.ACTION_GIVE_UP)

    # Request clears after the last reply, before the cooldown elapses.
    clears_at = last_query + 4.0
    assert clears_at < give_up
    events = run(
        params,
        40,
        requested=lambda now: now < clears_at,
        candidate_score=0.1,
        query_latency=3,
    )
    assert rsp.ACTION_GIVE_UP not in actions(events)
    assert rsp.STATE_EXHAUSTED not in [e[3] for e in events]
    assert actions(events).count(rsp.ACTION_QUERY) == params.max_attempts
    cleared = [e for e in events if e[2] == "request_cleared"]
    assert cleared and cleared[0][3] == rsp.STATE_IDLE
    assert events[-1][3] == rsp.STATE_IDLE


def test_cooldown_at_the_attempt_ceiling_checks_the_request_first():
    params = _last_attempt_params()
    state = rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN, attempts=2, cooldown_since_sec=100.0
    )
    cleared = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(now_sec=106.0, reinitialization_requested=False),
    )
    assert cleared.action == rsp.ACTION_NONE
    assert cleared.reason == "request_cleared"
    assert cleared.state.name == rsp.STATE_IDLE
    assert cleared.state.attempts == 0

    # Still requested: the ceiling still gives up.
    still = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(now_sec=106.0, reinitialization_requested=True),
    )
    assert still.action == rsp.ACTION_GIVE_UP
    assert still.reason == "attempts_exhausted"
    assert still.state.name == rsp.STATE_EXHAUSTED


def test_cooldown_at_the_ceiling_after_a_reset_still_cross_checks_the_recovery():
    params = _last_attempt_params()
    state = rsp.SupervisorState(
        name=rsp.STATE_COOLDOWN,
        attempts=2,
        last_reset_sec=90.0,
        cooldown_since_sec=100.0,
    )
    dec = rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(now_sec=106.0, reinitialization_requested=False),
    )
    assert dec.action == rsp.ACTION_QUERY
    assert dec.reason == "self_clear_cross_check_query"
    assert dec.state.name == rsp.STATE_VERIFYING


def test_reply_after_the_request_cleared_is_neither_published_nor_charged():
    params = _last_attempt_params()
    waiting = rsp.SupervisorState(
        name=rsp.STATE_AWAIT_CANDIDATES, attempts=1, query_issued_sec=10.0
    )
    for scores in ((0.95, 0.9), (0.1,), ()):
        dec = rsp.decide(
            params,
            waiting,
            rsp.SupervisorObservation(
                now_sec=12.0,
                reinitialization_requested=False,
                candidate_scores=scores,
            ),
        )
        assert dec.action == rsp.ACTION_NONE, scores
        assert dec.reason == "request_cleared"
        assert dec.state.name == rsp.STATE_IDLE
        assert dec.state.attempts == 0
        assert dec.state.candidate_scores == ()


def test_reply_after_the_request_cleared_keeps_the_cross_check_after_a_reset():
    params = _last_attempt_params()
    waiting = rsp.SupervisorState(
        name=rsp.STATE_AWAIT_CANDIDATES,
        attempts=1,
        query_issued_sec=10.0,
        last_reset_sec=2.0,
    )
    dec = rsp.decide(
        params,
        waiting,
        rsp.SupervisorObservation(
            now_sec=12.0, reinitialization_requested=False, candidate_scores=(0.95,)
        ),
    )
    assert dec.action == rsp.ACTION_NONE
    assert dec.reason == "request_cleared_during_query"
    assert dec.state.name == rsp.STATE_COOLDOWN
    assert dec.state.attempts == 1
    after = rsp.decide(
        params,
        dec.state,
        rsp.SupervisorObservation(now_sec=17.0, reinitialization_requested=False),
    )
    assert after.reason == "self_clear_cross_check_query"


@pytest.mark.parametrize(
    "name, reply",
    [
        (rsp.STATE_AWAIT_QUERY, None),
        (rsp.STATE_AWAIT_CANDIDATES, (0.0,)),
        (rsp.STATE_COOLDOWN, None),
    ],
)
def test_a_recovery_after_an_odometry_dropout_is_checked_without_a_reset(name, reply):
    """Koide outdoor_kidnap_a: scans matched 62-91 m off after a cover, before any reset."""
    state = rsp.SupervisorState(name=name, query_issued_sec=8.0, cooldown_since_sec=8.0)

    def tick(state, now, params=None, **obs):
        observation = rsp.SupervisorObservation(
            now_sec=now,
            reinitialization_requested=False,
            odometry_dropped_out=True,
            **obs,
        )
        return rsp.decide(
            params or rsp.SupervisorParams(enable_confirm_cross_check=True),
            state,
            observation,
        )

    dec = tick(state, 9.0, candidate_scores=reply)
    assert dec.state.name == rsp.STATE_COOLDOWN and dec.action == rsp.ACTION_NONE
    assert not rsp.reset_verification(dec.state)[0]
    dec = tick(dec.state, 15.0)
    assert dec.reason == "self_clear_cross_check_query"
    assert not rsp.reset_verification(dec.state)[0]
    right = tick(
        dec.state, 20.0, candidate_scores=(0.9,), cross_check_mismatch_m=0.2
    ).state
    assert rsp.reset_verification(right)[0]
    assert rsp.reset_verification(tick(right, 21.0).state)[0]
    wrong = tick(dec.state, 20.0, candidate_scores=(0.9,), cross_check_mismatch_m=62.0)
    assert wrong.reason == "cross_check_reseed"
    # Without the cross-check nothing could verify it: as before.
    off = tick(
        state,
        20.0,
        rsp.SupervisorParams(enable_confirm_cross_check=False),
        candidate_scores=reply,
    )
    assert off.reason == "request_cleared" and rsp.reset_verification(off.state)[0]


def test_an_answer_after_an_odometry_dropout_is_used_though_the_request_cleared():
    """Koide outdoor_kidnap_a: scans matched 62 m off as the right answer arrived."""
    dec = rsp.decide(
        rsp.SupervisorParams(enable_confirm_cross_check=True),
        rsp.SupervisorState(name=rsp.STATE_AWAIT_CANDIDATES, query_issued_sec=8.0),
        rsp.SupervisorObservation(
            now_sec=9.0,
            reinitialization_requested=False,
            candidate_scores=(0.95,),
            odometry_dropped_out=True,
        ),
    )
    assert dec.action == rsp.ACTION_PUBLISH_RESET
    assert dec.state.name == rsp.STATE_SETTLING


def test_an_odometry_dropout_during_standdown_starts_a_new_episode():
    """Covered again right after a confirmed recovery, the request never clears."""
    params = rsp.SupervisorParams(enable_confirm_cross_check=True)
    state = rsp.SupervisorState(
        name=rsp.STATE_STANDDOWN, request_since_sec=1.0, confirmed_attempts=3
    )

    def tick(state, now, dropped):
        return rsp.decide(
            params,
            state,
            rsp.SupervisorObservation(
                now_sec=now,
                reinitialization_requested=True,
                odometry_dropped_out=dropped,
            ),
        )

    assert tick(state, 9.0, False).state.name == rsp.STATE_STANDDOWN
    names = []
    for now in (9.0, 9.5, 10.0):
        dec = tick(state, now, True)
        state = dec.state
        names.append(state.name)
    assert dec.reason == "query_issued", names
    assert state.attempts == 0 and not rsp.reset_verification(state)[0]


def test_reply_while_an_alias_is_confirmed_is_still_used():
    # A confirmed alias keeps the episode going without the request.
    params = _last_attempt_params()
    waiting = rsp.SupervisorState(
        name=rsp.STATE_AWAIT_CANDIDATES,
        attempts=1,
        query_issued_sec=10.0,
        alias_confirmed=True,
    )
    dec = rsp.decide(
        params,
        waiting,
        rsp.SupervisorObservation(
            now_sec=12.0, reinitialization_requested=False, candidate_scores=(0.95,)
        ),
    )
    assert dec.action == rsp.ACTION_PUBLISH_RESET
    assert dec.reason == "reset_published"


def test_a_published_reset_is_unverified_until_the_episode_confirms_or_ends():
    state = rsp.initial_state()
    assert rsp.reset_verification(state)[0]
    # Before any reset, the localizer's own watchdog stops the robot.
    assert rsp.reset_verification(replace(state, name=rsp.STATE_AWAIT_QUERY))[0]
    for name in (
        rsp.STATE_SETTLING,
        rsp.STATE_VERIFYING,
        rsp.STATE_COOLDOWN,
        rsp.STATE_AWAIT_QUERY,
        rsp.STATE_AWAIT_CANDIDATES,
        rsp.STATE_EXHAUSTED,
    ):
        verified, why = rsp.reset_verification(
            replace(state, name=name, last_reset_sec=10.0)
        )
        assert not verified and name in why
    # A cross-check mismatch keeps it unverified until the next reset confirms.
    assert not rsp.reset_verification(
        replace(state, name=rsp.STATE_COOLDOWN, alias_confirmed=True)
    )[0]
    settling = replace(state, name=rsp.STATE_SETTLING, last_reset_sec=10.0)
    assert rsp.reset_verification(rsp._standdown_confirmed(settling))[0]
    assert rsp.reset_verification(rsp._reset_to_idle(settling, last_reset_sec=None))[0]


def _confirm_with_the_request_raised(params, attempts):
    """A verify answer that confirms the reset while the request is up again."""
    dec = rsp.decide(
        params,
        _verifying_state(attempts=attempts),
        rsp.SupervisorObservation(
            now_sec=101.0,
            reinitialization_requested=True,
            candidate_scores=(0.9,),
            cross_check_mismatch_m=0.5,
        ),
    )
    assert dec.reason == "recovery_confirmed"
    return dec.state


def _tick(params, state, now, requested=True, external_reset=False):
    return rsp.decide(
        params,
        state,
        rsp.SupervisorObservation(
            now_sec=now,
            reinitialization_requested=requested,
            external_reset=external_reset,
        ),
    )


def test_standdown_waits_for_the_request_edge_by_default():
    params = rsp.SupervisorParams()
    state = _confirm_with_the_request_raised(params, attempts=1)
    for now in (102.0, 200.0, 10000.0):
        dec = _tick(params, state, now)
        assert dec.reason == "standdown"
        state = dec.state


def test_standdown_resumes_when_the_request_never_clears():
    params = rsp.SupervisorParams(standdown_rearm_sec=5.0, max_attempts=3)
    state = _confirm_with_the_request_raised(params, attempts=1)
    dec = _tick(params, state, 101.5)
    assert dec.reason == "standdown"
    dec = _tick(params, dec.state, 106.0)
    assert dec.reason == "standdown"
    dec = _tick(params, dec.state, 106.5)
    assert dec.reason == "standdown_rearmed"
    # The bound is not cleared by the act it bounds.
    assert dec.state.attempts == 1
    dec = _tick(params, dec.state, 107.0)
    assert dec.action == rsp.ACTION_QUERY


def test_standdown_rearm_keeps_the_attempt_ceiling():
    params = rsp.SupervisorParams(standdown_rearm_sec=5.0, max_attempts=3)
    state = _confirm_with_the_request_raised(params, attempts=3)
    dec = _tick(params, state, 101.5)
    dec = _tick(params, dec.state, 106.5)
    assert dec.action == rsp.ACTION_GIVE_UP
    assert dec.state.name == rsp.STATE_EXHAUSTED


def test_standdown_rearm_starts_over_once_the_request_clears():
    params = rsp.SupervisorParams(standdown_rearm_sec=5.0, max_attempts=3)
    state = _confirm_with_the_request_raised(params, attempts=3)
    dec = _tick(params, state, 101.5)
    dec = _tick(params, dec.state, 103.0, requested=False)
    assert dec.reason == "standdown_cleared"
    assert dec.state.attempts == 0 and dec.state.confirmed_attempts == 0


def test_standdown_rearm_gives_an_external_reset_its_full_time():
    params = rsp.SupervisorParams(standdown_rearm_sec=5.0, max_attempts=3)
    state = _confirm_with_the_request_raised(params, attempts=3)
    dec = _tick(params, state, 101.5)
    dec = _tick(params, dec.state, 106.5, external_reset=True)
    assert dec.reason == "standdown"
    dec = _tick(params, dec.state, 111.0)
    assert dec.reason == "standdown"
    dec = _tick(params, dec.state, 111.5)
    assert dec.reason == "standdown_rearmed" and dec.state.attempts == 0


def test_light_check_confirms_or_is_followed_by_the_search():
    params = rsp.SupervisorParams(max_attempts=3)
    state = _verifying_state(attempts=1, last_reset_sec=95.0)

    def reply(now, **change):
        fields = {"candidate_scores": (0.9,), "cross_check_light": True, **change}
        return _ambiguous_answer(now, **fields)

    dec = rsp.decide(params, state, reply(110.0, cross_check_mismatch_m=0.3))
    assert dec.reason == "recovery_confirmed"
    # Another place, no place, or no answer at all: the search decides, and neither
    # reseeds, counts as a repeat nor spends an attempt before.
    for change in (
        {"cross_check_mismatch_m": 40.0},
        {"candidate_scores": (0.0,), "cross_check_mismatch_m": math.inf},
        {"candidate_scores": (), "cross_check_mismatch_m": None},
    ):
        dec = rsp.decide(params, state, reply(110.0, **change))
        assert dec.action == rsp.ACTION_QUERY, change
        assert dec.reason == "cross_check_full_query"
        assert dec.state.name == rsp.STATE_VERIFYING
        assert dec.state.query_issued_sec == 110.0
        assert (dec.state.attempts, dec.state.cross_check_retries) == (1, 0)


def test_travel_log_knows_the_way_only_where_the_speed_is_known():
    log = rsp.TravelLog(max_gap_sec=1.0)
    assert log.travelled(10.0, 20.0) is None
    for i in range(101):  # 10 to 20 s: stands until 15 s, then 2 m/s backwards
        log.add(10.0 + 0.1 * i, 0.0 if i <= 50 else -2.0)
    assert log.travelled(10.0, 15.0) == 0.0
    assert log.travelled(9.5, 14.95) == 0.0
    assert log.travelled(16.0, 18.0) == pytest.approx(4.0)
    assert log.travelled(18.0, 20.5) == pytest.approx(5.0)
    assert log.travelled(14.0, 16.05) == pytest.approx(2.1)
    assert log.travelled(12.03, 12.05) == 0.0  # between two samples
    assert log.travelled(12.0, 12.0) == 0.0
    # Not measured at either end or in between.
    assert log.travelled(8.9, 15.0) is None
    assert log.travelled(15.0, 21.1) is None
    log.add(25.0, 0.0)
    assert log.travelled(18.0, 25.0) is None
    assert log.travelled(21.0, 22.0) is None
    log.add(25.5, math.nan)
    assert log.travelled(25.0, 25.5) == math.inf
    log.add(3.0, 0.0)  # the clock went back
    assert log.travelled(25.0, 25.5) is None
    assert log.travelled(3.0, 3.5) == 0.0


# --- Gate: an unverified reset outlives a give-up ------------------------------


class _Loop:
    """decide() at 2 Hz with the resets that it publishes really published."""

    def __init__(self, **params):
        params = {"max_attempts": 1, "settle_timeout_sec": 3.0, **params}
        self.params = rsp.SupervisorParams(**params)
        self.state, self.now, self.reasons = rsp.initial_state(), 100.0, []

    def tick(self, requested, **obs):
        self.now += 0.5
        obs = rsp.SupervisorObservation(
            now_sec=self.now, reinitialization_requested=requested, **obs
        )
        dec = rsp.decide(self.params, self.state, obs)
        self.state = dec.state
        self.reasons.append(dec.reason)
        return dec

    def until(self, reason, requested, limit=200, **obs):
        for _ in range(limit):
            dec = self.tick(requested, **obs)
            if dec.reason == reason:
                return dec
        raise AssertionError((reason, self.reasons[-10:]))

    def held(self):
        return not rsp.reset_verification(self.state)[0]

    def give_up_after_a_reset(self):
        self.until("query_issued", True)
        assert self.tick(True, candidate_scores=(0.9,)).reason == "reset_published"
        self.until("recovery_failed_exhausted", True)


def test_a_give_up_checks_its_reset_before_it_clears():
    loop = _Loop()
    loop.give_up_after_a_reset()
    dec = loop.tick(False)
    assert dec.reason == "exhausted_cross_check_query"
    assert dec.action == rsp.ACTION_QUERY
    assert loop.held()
    dec = loop.tick(False, candidate_scores=(0.9,), cross_check_mismatch_m=0.3)
    assert dec.reason == "recovery_confirmed"
    assert not loop.held()


@pytest.mark.parametrize(
    "answer",
    [
        {"candidate_scores": (0.9,), "cross_check_mismatch_m": 40.0},
        {"candidate_scores": (0.0,), "cross_check_mismatch_m": math.inf},
        {"candidate_scores": ()},
    ],
)
def test_a_give_up_holds_until_a_check_agrees(answer):
    loop = _Loop()
    loop.give_up_after_a_reset()
    asked = []
    for _ in range(600):
        dec = loop.tick(False, **(answer if asked and asked[-1] == loop.now else {}))
        assert loop.held(), loop.reasons[-5:]
        assert dec.action != rsp.ACTION_PUBLISH_RESET
        if dec.action == rsp.ACTION_QUERY:
            asked.append(loop.now)
    gaps = [b - a for a, b in zip(asked, asked[1:])]
    assert len(asked) >= 8
    # An answer that does not agree needs a full search: not back to back.
    assert min(gaps) >= (5.0 if answer["candidate_scores"] == () else 30.0)
    while loop.state.name != rsp.STATE_VERIFYING:
        loop.tick(False)
    loop.tick(False, candidate_scores=(0.9,), cross_check_mismatch_m=0.3)
    assert not loop.held()


@pytest.mark.parametrize("requested", [False, True])
def test_a_pose_from_an_operator_ends_the_hold_of_a_give_up(requested):
    loop = _Loop()
    loop.give_up_after_a_reset()
    assert loop.held()
    loop.tick(requested, external_reset=True)
    assert not loop.held()
    assert loop.tick(False).action == rsp.ACTION_NONE
    assert loop.state.name == rsp.STATE_IDLE


def test_a_give_up_waits_for_the_inputs_before_it_checks():
    loop = _Loop()
    loop.give_up_after_a_reset()
    for _ in range(20):
        assert loop.tick(False, inputs_healthy=False).action == rsp.ACTION_NONE
        assert loop.held()
    assert loop.tick(False, inputs_healthy=True).action == rsp.ACTION_QUERY


def test_a_give_up_without_a_reset_or_a_check_clears_as_before():
    loop = _Loop()
    loop.until("query_issued", True)
    loop.tick(True, candidate_scores=(0.0,))
    loop.until("attempts_exhausted", True)
    assert loop.tick(False).reason == "exhausted_cleared"
    loop = _Loop(enable_confirm_cross_check=False)
    loop.give_up_after_a_reset()
    assert loop.tick(False).reason == "exhausted_cleared"


def test_a_request_that_clears_before_the_next_query_still_checks_the_reset():
    loop = _Loop(max_attempts=3)
    loop.until("query_issued", True)
    loop.tick(True, candidate_scores=(0.9,))
    loop.until("cooldown_elapsed", True)
    loop.tick(False)
    assert loop.held()
    dec = loop.until("self_clear_cross_check_query", False)
    assert dec.action == rsp.ACTION_QUERY
    assert loop.held()
