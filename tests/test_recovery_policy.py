"""Rules only. Drive the supervisor with quantized STS frames and SI endpoints."""
from dataclasses import FrozenInstanceError

import pytest

from so101_arm_bridge.grasp_observer import Feedback
from so101_arm_bridge.recovery_policy import (
    BenchZone, Decision, RuleRecovery, relative_effort, valid_prefix,
)
from so101_arm_bridge.wire import ProtocolError


# The jaw, shoulder, elbow and wrist currents have nonzero unloaded offsets.
BASELINE = (3200, 14, 2)
POSE = (.12, 0., 0., 0., 0., 0., .018, *([0.]*6), .044, 0., 0., 0., .240)
OPEN_ONLY = BenchZone(allow_release=True)
BOTH = BenchZone(allow_release=True, allow_lower=True)
HELD = (44, 6)
LIGHT = (0, 0)
CONTACT = (-27, 0)


def axis(row, i, value):
    return (*row[:i], value, *row[i+1:])


def sample(ms, effort=HELD):
    arm, grip = effort
    return Feedback(ms, (2650, 2050, 2046, 2047), (-2-grip, -6-arm, 5, 3))


class Trial:
    """Advance one real sample interval. Perfect tracking unless overridden."""
    def __init__(self, zone=BOTH, trigger="grasp_alert", anchor=POSE):
        self.rule = RuleRecovery(zone, BASELINE, trigger)
        self.anchor = anchor
        self.t = 0

    def tick(self, effort=HELD, measured=None):
        row = self.anchor
        obs = row if measured is None else measured
        decision = self.rule.update(sample(self.t, effort), obs, row, self.t+20)
        self.t += 20
        assert decision.phase == self.rule.phase
        if decision.phase == "STOP":
            assert decision.target is None and decision.reason
        else:
            assert decision.reason is None and isinstance(decision.target, tuple)
            self.anchor = decision.target
            # No motion of either arm, the right jaw, or the base.
            assert len(self.anchor) == 18
            assert all(row[i] == self.anchor[i] for i in range(18) if i not in (6,17))
            assert 0 <= row[17]-self.anchor[17] <= .0008+1e-12
            assert 0 <= self.anchor[6]-row[6] <= .00061+1e-12
            assert row[6] == self.anchor[6] or row[17] == self.anchor[17]
        return decision

    def repeat(self, count, effort=HELD, measured=None):
        for _ in range(count):
            result = self.tick(effort, measured)
        return result

    def until(self, phase, effort=HELD):
        for _ in range(245):
            result = self.tick(effort)
            if result.phase == phase:
                return result
            assert result.phase != "STOP", result
        pytest.fail(f"never reached {phase}")


@pytest.mark.parametrize("release,lower", [(False,True), (1,False), (True,1),
                                           ("yes",True), (None,False), (True,None)])
def test_permissions_must_be_explicit_and_consistent(release, lower):
    with pytest.raises(ValueError):
        BenchZone(release, lower)


def test_zone_defaults_to_no_motion_and_cannot_change_mid_attempt():
    zone = BenchZone()
    assert not zone.allow_release and not zone.allow_lower
    with pytest.raises(FrozenInstanceError):
        zone.allow_release = True


@pytest.mark.parametrize("zone,base,trigger", [
    (True,BASELINE,"set_down"), (None,BASELINE,"grasp_alert"),
    (BOTH,BASELINE,"regrasp"), (BOTH,BASELINE,""), (BOTH,(),"grasp_alert"),
    (BOTH,(3200,14,False),"set_down"), (BOTH,(3200,float("nan"),0),"grasp_alert"),
])
def test_bad_context(zone, base, trigger):
    with pytest.raises(ValueError):
        RuleRecovery(zone, base, trigger)


def test_effort_order_sign_and_baseline():
    f = Feedback(0, (2650,2050,2046,2047), (-8,-22,11,4))
    assert relative_effort(f, BASELINE) == (23,6)
    assert relative_effort(sample(20, CONTACT), BASELINE) == CONTACT
    assert relative_effort(sample(40, LIGHT), BASELINE) == LIGHT
    with pytest.raises(ProtocolError):
        RuleRecovery(BOTH, BASELINE, "grasp_alert").update(
            Feedback(20,f.position,None), POSE, POSE, 40)


def test_prefix_includes_every_acknowledged_point():
    next_row = axis(axis(POSE, 0, .127), 17, .2416)
    final = axis(axis(next_row, 0, .134), 17, .2432)
    assert valid_prefix([POSE,next_row]) and valid_prefix([POSE,next_row,final])
    assert not valid_prefix([])
    assert not valid_prefix([POSE])
    assert not valid_prefix([POSE]*4)
    assert not valid_prefix([POSE,axis(POSE,3,.01),POSE])


@pytest.mark.parametrize("i,value", [
    (0,-.002), (0,.211), (0,.131), (1,.01), (4,-.01), (6,.014), (6,.022),
    (6,.019), (6,.017), (7,.001), (12,-.01), (13,.043), (14,.001),
    (15,-.001), (16,.001), (17,.199), (17,.262), (17,.2399), (17,.24161),
])
def test_foreign_pose_descent_or_opening_invalidates_prefix(i, value):
    assert not valid_prefix([POSE,axis(POSE,i,value)])


@pytest.mark.parametrize("observed,now", [(20,19), (20,61), (0,True), (20,40.0)])
def test_stale_future_or_invalid_clock(observed, now):
    rule = RuleRecovery(BOTH, BASELINE, "set_down")
    with pytest.raises(ProtocolError):
        rule.update(sample(observed), POSE, POSE, now)


@pytest.mark.parametrize("stamp", [0,20,39,41,60])
def test_sample_must_follow_previous_by_exactly_one_period(stamp):
    rule = RuleRecovery(BOTH, BASELINE, "grasp_alert")
    assert rule.update(sample(20), POSE, POSE, 60).phase == "HOLD"
    with pytest.raises(ProtocolError):
        rule.update(sample(stamp), POSE, POSE, stamp+40)


@pytest.mark.parametrize("which", ["anchor","measured"])
@pytest.mark.parametrize("bad", [POSE[:-1], axis(POSE,3,float("inf")), axis(POSE,6,True)])
def test_malformed_si_vector(which, bad):
    rule = RuleRecovery(BOTH, BASELINE, "grasp_alert")
    rows = dict(anchor=POSE, measured=POSE)
    rows[which] = bad
    with pytest.raises(ValueError):
        rule.update(sample(0), now=20, **rows)


@pytest.mark.parametrize("effort", [(236,6), (-236,6), (44,41), (44,-41)])
def test_overload_is_immediate_and_terminal(effort):
    s = Trial()
    assert s.tick(effort) == Decision("STOP",reason="outside_recovery_envelope")
    with pytest.raises(ProtocolError):
        s.tick()


@pytest.mark.parametrize("idx,delta", [(6,.0041), (6,-.0041), (17,.0121), (17,-.0121),
                                      (14,.0201), (15,-.0201), (16,.0201)])
def test_arm_or_drive_tracking_failure(idx, delta):
    s = Trial()
    assert s.tick(measured=axis(POSE,idx,POSE[idx]+delta)).reason == "outside_recovery_envelope"


@pytest.mark.parametrize("zone,trigger,effort,classification,reason", [
    (BenchZone(),"grasp_alert",CONTACT,"RESIDUAL","verify_support"),
    (BenchZone(),"grasp_alert",LIGHT,"UNLOADED","verify_support"),
    (BOTH,"set_down",LIGHT,"UNLOADED","verify_support"),
    (BOTH,"set_down",CONTACT,"RESIDUAL","verify_support"),
    (OPEN_ONLY,"grasp_alert",HELD,"LOADED","no_setdown_path"),
    (BenchZone(),"set_down",HELD,"LOADED","no_setdown_path"),
])
def test_permissions_cannot_be_inferred_from_motor_evidence(zone, trigger, effort, classification, reason):
    s = Trial(zone,trigger)
    assert s.repeat(30,effort).phase == "HOLD" and s.anchor == POSE
    assert s.tick(effort).reason == reason
    assert s.rule.classification == classification


@pytest.mark.parametrize("effort,classification", [

    (CONTACT,"RESIDUAL"), ((-10,1),"RESIDUAL"),
])
def test_only_stationary_opening_for_residual(effort, classification):
    s = Trial(OPEN_ONLY)
    assert s.repeat(30,effort).phase == "HOLD" and s.anchor == POSE
    assert s.tick(effort).phase == "OPEN" and s.rule.classification == classification
    s.until("CHECK",effort)
    assert s.anchor == axis(POSE,6,.044)
    assert s.repeat(9,LIGHT).phase == "CHECK"
    assert s.tick(LIGHT).reason == "open_unloaded_verify_clearance"


def test_slow_slip_remains_in_hold_while_effort_still_positive():
    s = Trial()
    # Similar to the slow-loss case. At 300 ms it is still carrying a load.
    assert s.repeat(16,(36,3)).phase == "HOLD" and s.anchor == POSE
    assert s.repeat(6,(23,2)).phase == "HOLD" and s.anchor == POSE
    assert s.repeat(8,LIGHT).phase == "HOLD" and s.anchor == POSE
    assert s.tick(LIGHT).reason == "verify_support"
    assert s.anchor[17] == POSE[17] and s.rule.classification == "UNLOADED"


def test_noisy_load_requires_six_consecutive_samples_not_a_mean():
    s = Trial()
    s.repeat(25,HELD)
    s.tick(LIGHT)
    assert s.repeat(5,HELD).phase == "HOLD"
    assert s.tick(HELD).phase == "LOWER" and s.rule.classification == "LOADED"


@pytest.mark.parametrize("evidence", [(17,4), (30,1), (7,0), (-9,0), (-30,2)])
def test_ambiguous_effort_times_out_without_moving(evidence):
    s = Trial()
    assert s.repeat(50,evidence).phase == "HOLD"
    assert s.tick(evidence).reason == "ambiguous_load"
    assert s.anchor == POSE


def test_ambiguous_if_lift_does_not_settle_within_two_mm():
    s = Trial()
    assert s.repeat(51,LIGHT,axis(POSE,17,.237)).reason == "ambiguous_load"
    assert s.anchor == POSE


@pytest.mark.parametrize("trigger", ["grasp_alert","set_down"])
def test_loaded_set_down_waits_for_support_before_opening(trigger):
    s = Trial(BOTH,trigger)
    assert s.repeat(31,(18,2)).phase == "LOWER" and s.anchor == POSE
    s.until("SUPPORT")
    assert s.anchor == axis(POSE,17,.200)
    assert s.repeat(8,(8,4)).phase == "SUPPORT" and s.anchor[6] == .018
    assert s.tick((8,4)).phase == "OPEN"
    s.until("CHECK",LIGHT)
    assert s.anchor == axis(axis(POSE,17,.200),6,.044)
    assert s.repeat(10,LIGHT).reason == "open_unloaded_verify_clearance"


def test_repeated_weak_load_away_from_surface_stops_descent():
    s = Trial()
    s.until("LOWER")
    assert s.tick((9,2)).phase == "LOWER"
    assert s.tick(HELD).phase == "LOWER"
    assert s.tick((44,0)).phase == "LOWER"
    assert s.tick((9,2)).reason == "load_changed_during_descent"
    assert s.anchor[17] > .210 and s.anchor[6] == .018


def test_load_may_transfer_inside_the_last_cm_but_still_needs_confirmation():
    s = Trial(anchor=axis(POSE,17,.209))
    s.until("LOWER")
    s.until("SUPPORT",LIGHT)
    assert s.repeat(8,LIGHT).phase == "SUPPORT" and s.anchor[6] == .018
    assert s.tick(LIGHT).phase == "OPEN"


@pytest.mark.parametrize("cause", ["effort","height","noise"])
def test_unverified_support_never_opens(cause):
    s = Trial(trigger="set_down")
    s.until("SUPPORT")
    obs = axis(s.anchor,17,.202) if cause == "height" else s.anchor
    for i in range(35):
        a = 9 if cause == "effort" or (cause == "noise" and i%5==0) else 4
        result = s.tick((a,4),obs)
    assert result.reason == "support_unverified" and s.anchor[6] == .018


def test_load_return_while_opening_aborts():
    s = Trial()
    s.until("OPEN",CONTACT)
    assert s.tick((16,1)).reason == "load_returned"


@pytest.mark.parametrize("cause", ["width","effort"])
def test_release_must_be_observed_at_the_target_width(cause):
    s = Trial()
    s.until("CHECK",CONTACT)
    obs = axis(s.anchor,6,.042) if cause == "width" else s.anchor
    effort = CONTACT if cause == "effort" else LIGHT
    assert s.repeat(30,effort,obs).reason == "release_unverified"


def test_absolute_time_budget_applies_across_all_phases():
    s = Trial(anchor=axis(axis(POSE,6,.015),17,.261))
    s.repeat(44,(12,2))
    s.until("LOWER")
    s.until("SUPPORT")
    s.repeat(27,HELD)
    s.until("OPEN",LIGHT)
    result = s.until("STOP",LIGHT)
    assert result.reason == "recovery_timeout" and s.t-20 == s.rule.BUDGET_MS


@pytest.mark.parametrize("bad", [
    (), POSE[:-1], (*POSE,0.), axis(POSE,2,float("nan")), axis(POSE,13,float("nan")),
    axis(POSE,14,False), axis(POSE,13,.04405), axis(POSE,2,.0000005),
])
def test_malformed_prefix_or_drift_of_nominally_fixed_channel_fails_closed(bad):
    assert not valid_prefix([POSE,bad])


@pytest.mark.parametrize("now", [120, 130, 140])
def test_receipt_clock_must_advance_even_with_two_fresh_samples(now):
    rule = RuleRecovery(BOTH, BASELINE, "grasp_alert")
    assert rule.update(sample(100),POSE,POSE,140).phase == "HOLD"
    with pytest.raises(ProtocolError):
        rule.update(sample(120),POSE,POSE,now)


def test_substantial_load_return_after_set_down_stops_release():
    s = Trial(trigger="set_down")
    s.until("SUPPORT")
    s.until("OPEN",LIGHT)
    before = s.anchor
    result = s.tick((110,6))
    assert result.reason == "load_returned" and s.anchor == before


@pytest.mark.parametrize("effort",[LIGHT,(6,1),(-6,-1)])
def test_near_zero_alone_never_opens_even_with_bench_permission(effort):
    s = Trial(BOTH)
    assert s.repeat(31,effort).reason=="verify_support"
    assert s.anchor==POSE and s.rule.classification=="UNLOADED"


def test_early_transfer_needs_sustained_opposition_with_grip():
    s = Trial(anchor=axis(POSE,17,.219))
    s.until("LOWER")
    original = s.anchor
    assert s.tick((-12,3)).phase=="SUPPORT" and s.anchor==original
    assert s.repeat(35,LIGHT).reason=="support_unverified"
    assert s.anchor==original
    s = Trial(anchor=original)
    s.until("LOWER")
    assert s.tick((-12,3)).phase=="SUPPORT"
    assert s.repeat(9,(-12,3)).phase=="OPEN" and s.anchor==original
