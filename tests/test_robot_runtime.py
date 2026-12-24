"""Policy-facing lifecycle and timing against native firmware and virtual STS buses."""
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
import subprocess
from threading import Event, Thread

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.robot_runtime import RobotRuntime
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from tools.lib.executor_timing import DelayedLab
from tools.lib.feedback_bus import RegisterBus


ROOT = Path(__file__).resolve().parents[1]
PROFILE = load_profile(ROOT/"config/robot/g474_orin.json")
GEOMETRY = ROOT/"config/home_assistant/s4_base.nominal.json"
PORTS = (WholeBodyLab, DelayedLab)


@pytest.fixture(scope="session")
def library(tmp_path_factory):
    build = tmp_path_factory.mktemp("runtime_c")
    subprocess.run(["cmake", "-S", ROOT/"firmware/whole_body_sil", "-B", build], check=True)
    subprocess.run(["cmake", "--build", build, "--parallel", "2"], check=True)
    return build/"libwhole_body_sil.so"


@pytest.fixture
def make(library):
    sessions = []

    def create(port=WholeBodyLab, *, start=True, **options):
        lab = port(PROFILE, library, GEOMETRY, motor_bus=RegisterBus())
        runtime = RobotRuntime(lab, **options)
        sessions.append(runtime)
        if start:
            runtime.initialize()
            runtime.arm()
        return runtime, lab

    yield create
    for runtime in sessions:
        runtime.close()


def move(observation, speed=.008, count=1, **timing):
    return observation.action("base_velocity", [[speed, 0., 0.]]*count, **timing)


def finish(runtime):
    for _ in range(32):
        if not runtime.is_running():
            return
        runtime.step()
    pytest.fail("policy stopped producing but runtime never stopped")


@pytest.mark.parametrize("port", PORTS)
def test_lifecycle_and_stationary_confirmation(make, port):
    runtime, lab = make(port, start=False)
    assert runtime.state == "NEW"
    for premature in (runtime.arm, runtime.get_observation, runtime.step, runtime.switch_policy):
        with pytest.raises(ProtocolError):
            premature()
    names = runtime.initialize()
    assert runtime.state == "READY" and not lab.armed
    obs = runtime.arm()
    assert runtime.state == "ARMED" and runtime.is_running()
    assert obs is runtime.get_observation()
    assert obs.names == names and len(names) == len(obs.motors) == 18
    assert obs.measured == obs.applied == obs.anchor == obs.features[-18:]
    assert obs.ticket.boot == lab.boot and obs.ticket.profile_crc32 == PROFILE.crc32
    assert "tcp_pose" not in runtime.formats
    runtime.submit_action(move(obs, count=4))
    next_obs = runtime.step()
    assert runtime.state == "RUNNING" and lab.read().queued == 1
    assert next_obs.anchor != next_obs.applied == obs.applied
    runtime.stop()
    assert runtime.state == "STOPPING" and not runtime.is_running()
    assert runtime.remaining == lab.read().queued == 0
    assert not runtime.post_action(move(next_obs))
    for forbidden in (runtime.initialize, runtime.arm, runtime.step, runtime.get_observation):
        with pytest.raises(ProtocolError):
            forbidden()
    for _ in range(2):
        runtime.poll_stop()
        assert runtime.state == "STOPPING"
    for _ in range(6):
        runtime.poll_stop()
    assert runtime.state == "STOPPED" and not any(lab.plant.last_speeds)
    runtime.close()
    runtime.close()
    assert runtime.state == "CLOSED"


@pytest.mark.parametrize("port", PORTS)
@pytest.mark.parametrize("period", [200, 100, 40, 20])
def test_continuous_5_to_50_hz_policy_on_one_50_hz_stream(make, port, period):
    runtime, lab = make(port)
    obs = runtime.get_observation()
    start = obs.now_ms
    applied = {obs.applied_ms: obs.applied}
    for i in range(50):
        if i*20 % period == 0:
            points = runtime.submit_action(move(obs, dt_ms=period))
            assert len(points) == period//20
            applied.update({p.at: p.target for p in points})
        obs = runtime.step()
        assert obs.now_ms == lab.now == start+(i+1)*20
        assert 0 <= obs.now_ms-obs.ticket.observed_ms <= 40
        assert len(obs.features) == 49
        assert obs.features[-18:] == obs.applied == applied[obs.applied_ms]
        assert runtime.state == "RUNNING" and lab.read().fault == "OK"
    assert runtime.counts["admitted"] == 1000//period
    assert runtime.counts["hold"] == 0 and obs.applied[14] == pytest.approx(.008)


@pytest.mark.parametrize("port", PORTS)
def test_deadline_excludes_exact_application_or_delayed_receipt(make, port):
    runtime, lab = make(port)
    obs = runtime.get_observation()
    margin = 40 + getattr(lab, "final_receipt_ms", 0)
    ttl = obs.now_ms-obs.ticket.observed_ms + margin
    with pytest.raises(ValueError):
        runtime.submit_action(move(obs, ttl_ms=ttl))
    assert runtime.state == "ARMED" and not runtime.remaining
    plan = runtime.submit_action(move(obs, count=10, ttl_ms=ttl+1))
    assert len(plan) == 1 and plan[0].at == obs.now_ms+40
    finish(runtime)
    assert runtime.reason == "policy_timeout"
    assert runtime.now_ms == obs.ticket.observed_ms+ttl
    assert runtime.remaining == lab.read().queued == 0


@pytest.mark.parametrize("port", PORTS)
def test_invalid_replacement_cannot_change_a_plan_or_extend_its_lease(make, port):
    runtime, lab = make(port)
    initial = runtime.get_observation()
    original = move(initial, count=10, ttl_ms=180)
    points = runtime.submit_action(original)
    fresh = runtime.step()
    before = (runtime.remaining, lab.read().queued, fresh.anchor)
    for invalid in (original, move(fresh, ttl_ms=20),
                    fresh.action("base_velocity", [[.012, 0., 0.], [2., 0., 0.]])):
        with pytest.raises(ValueError):
            runtime.submit_action(invalid)
        assert (runtime.remaining, lab.read().queued, runtime.get_observation().anchor) == before
    assert runtime.step().anchor == points[1].target
    finish(runtime)
    assert runtime.counts["admitted"] == 1 and runtime.counts["rejected"] == 3
    assert runtime.now_ms < initial.ticket.observed_ms+180
    assert runtime.reason == "policy_timeout"


def test_action_copies_input_and_rejects_forged_or_foreign_tickets(make):
    runtime, _ = make()
    other, _ = make()
    obs = runtime.get_observation()
    rows = [[.01, 0., 0.]]
    action = obs.action("base_velocity", rows)
    rows[0][0] = .5
    assert action.rows == ((.01, 0., 0.),)
    with pytest.raises(FrozenInstanceError):
        obs.ticket.sample = 999
    with pytest.raises(TypeError):
        obs.sensors["rgbd"] = None
    with pytest.raises(TypeError):
        runtime.formats["whole_body"] = 17
    for forged in (other.get_observation().ticket, replace(obs.ticket, boot=999),
                   replace(obs.ticket, observed_ms=obs.ticket.observed_ms+1),
                   replace(obs.ticket, sensor_deadline_ms=999)):
        foreign = replace(action, ticket=forged)
        assert not runtime.post_action(foreign)
        with pytest.raises(ValueError):
            runtime.submit_action(foreign)
    runtime.submit_action(action)
    assert not runtime.post_action(action)


@pytest.mark.parametrize("kind, start, delta", [
    ("left_arm", 0, .01), ("right_arm", 7, -.01), ("lift", 17, .001)])
def test_partial_action_preserves_committed_axes_and_brakes_base(make, kind, start, delta):
    runtime, _ = make(DelayedLab)
    obs = runtime.get_observation()
    target = list(obs.anchor)
    target[0], target[7], target[14], target[17] = .01, -.01, .008, .201
    runtime.submit_action(obs.action("whole_body", [target]))
    latest = runtime.step()
    assert latest.applied != latest.anchor
    expected = list(latest.anchor)
    expected[14:17] = [0., 0., 0.]
    expected[start] += delta
    values = expected[start:start+runtime.formats[kind]]
    plan = runtime.submit_action(latest.action(kind, [values]))
    assert plan[0].target == pytest.approx(expected)


@pytest.mark.parametrize("kind, rows", [
    ("left_arm", [[0.]*6]), ("right_arm", [[0.]*8]), ("lift", [[True]]),
    ("lift", [[float("nan")]]), ("base_velocity", []), ("unknown", [[0.]])])
def test_malformed_action_cannot_enter_mailbox(make, kind, rows):
    runtime, _ = make()
    with pytest.raises(ValueError):
        runtime.get_observation().action(kind, rows)
    assert runtime.state == "ARMED" and not runtime.remaining


def test_switch_revokes_prior_mail_and_tail_but_keeps_committed_motion(make):
    runtime, lab = make()
    first = runtime.get_observation()
    plan = runtime.submit_action(move(first, count=8))
    old = runtime.step()
    assert runtime.post_action(move(old, -.02))
    current = runtime.switch_policy()
    assert current.ticket.generation == old.ticket.generation+1
    assert runtime.remaining == 0 and lab.read().queued == 1
    assert current.anchor == old.anchor == plan[0].target
    assert not runtime.post_action(move(old))
    with pytest.raises(ValueError):
        runtime.submit_action(move(old))
    next_obs = runtime.step()
    assert next_obs.applied == plan[0].target and next_obs.anchor[14:17] == (0., 0., 0.)
    assert runtime.counts["admitted"] == 1 and runtime.counts["hold"] == 1
    assert runtime.post_action(move(next_obs, -.01))
    assert runtime.step().anchor[14] == pytest.approx(-.01)


@pytest.mark.parametrize("port", PORTS)
@pytest.mark.parametrize("preload", [False, True])
def test_watchdog_holds_then_stops_without_refresh_on_switch(make, port, preload):
    runtime, lab = make(port, timeout_ms=260)
    first = runtime.get_observation()
    if preload:
        runtime.submit_action(move(first, count=4, ttl_ms=140))
    runtime.switch_policy()
    assert runtime.step().anchor == first.anchor
    runtime.switch_policy()
    finish(runtime)
    assert runtime.reason == "policy_timeout" and runtime.counts["hold"] > 0
    deadline = first.ticket.observed_ms + (140 if preload else 260)
    assert deadline-20 <= runtime.now_ms < deadline
    assert runtime.remaining == lab.read().queued == 0


def test_latest_mail_wins_and_inference_never_waits_on_control_side_io(make):
    entered, posted = Event(), Event()
    results = []

    def source(now):
        if now >= 60 and not entered.is_set():
            entered.set()
            assert posted.wait(3), "get_observation/post_action locked behind sensor I/O"
        return {}

    runtime, _ = make(sensors=source)
    oldest = runtime.get_observation()
    previous = runtime.step()

    def infer():
        if entered.wait(3):
            obs = runtime.get_observation()
            results.extend([obs is previous, runtime.post_action(move(oldest)),
                            runtime.post_action(move(obs, -.01)), runtime.post_action(move(oldest))])
            posted.set()

    thread = Thread(target=infer, daemon=True)
    thread.start()
    runtime.step()
    thread.join(3)
    assert not thread.is_alive() and results == [True, True, True, False]
    assert runtime.counts["admitted"] == 0
    assert runtime.step().anchor[14] == pytest.approx(-.01)
    assert runtime.counts["admitted"] == 1 and not runtime.post_action(move(previous))


@pytest.mark.parametrize("port", PORTS)
def test_stale_mail_is_rejected_without_disturbing_newer_control_cycles(make, port):
    runtime, _ = make(port)
    stale = move(runtime.get_observation(), ttl_ms=110)
    for _ in range(4):
        runtime.step()
    assert runtime.post_action(stale)
    obs = runtime.step()
    assert runtime.counts["rejected"] == 1 and runtime.counts["admitted"] == 0
    assert obs.anchor[14] == 0.
    assert runtime.post_action(move(obs))
    assert runtime.step().anchor[14] == pytest.approx(.008)


class SingleFrame:
    def __init__(self):
        self.captured = None
        self.closed = 0

    def __call__(self, now):
        if self.captured is not None:
            return {}
        self.captured = now
        return {"rgbd": (now, b"rgb"), "lidar": (now, (1., 2.))}

    def close(self):
        self.closed += 1


def test_optional_frames_expire_independently_without_changing_old_observation(make):
    source = SingleFrame()
    runtime, _ = make(sensors=source)
    first = obs = runtime.get_observation()
    for _ in range(21):
        runtime.submit_action(move(obs))
        obs = runtime.step()
        age = obs.now_ms-source.captured
        assert ("rgbd" in obs.sensors) == (age < 200)
        assert ("lidar" in obs.sensors) == (age < 400)
    assert runtime.counts["sensor_expired"] == 2
    assert first.sensors["rgbd"].payload == b"rgb" and not obs.sensors
    runtime.close()
    runtime.close()
    assert source.closed == 1


def test_missing_and_expiring_required_frames_prevent_start_or_stop_stream(make):
    with pytest.raises(ValueError):
        make(start=False, required_sensors={"rgbd": 200})
    missing, lab = make(start=False, sensors=lambda now: {}, required_sensors={"rgbd": 200})
    with pytest.raises(ProtocolError):
        missing.initialize()
    assert missing.state == "NEW" and not lab.armed
    source = SingleFrame()
    runtime, lab = make(sensors=source, required_sensors={"rgbd": 100})
    finish(runtime)
    assert runtime.reason == "sensor_timeout/rgbd"
    assert runtime.now_ms == source.captured+100
    assert runtime.remaining == lab.read().queued == 0
    with pytest.raises(ProtocolError):
        runtime.get_observation()


@pytest.mark.parametrize("port", PORTS)
def test_required_capture_deadline_bounds_plan_even_when_new_sensor_frames_arrive(make, port):
    source = SingleFrame()
    runtime, lab = make(port, sensors=source, required_sensors={"rgbd": 150, "lidar": 200})
    obs = runtime.get_observation()
    assert obs.ticket.sensor_deadline_ms == source.captured+150
    plan = runtime.submit_action(move(obs, count=20))
    deadline = obs.ticket.sensor_deadline_ms
    assert deadline-20 <= plan[-1].at+getattr(lab, "final_receipt_ms", 0) < deadline
    source.captured = None
    assert runtime.step().ticket.sensor_deadline_ms > deadline
    finish(runtime)
    assert runtime.now_ms < deadline and runtime.reason == "policy_timeout"


@pytest.mark.parametrize("invalid", ["future", "duplicate", "backwards", "null"])
def test_bad_sensor_timestamp_or_payload_stops_and_revokes_tickets(make, invalid):
    source = SingleFrame()

    def fault(now):
        if source.captured is None or now == source.captured:
            return source(now)
        stamp = {"future": now+1, "duplicate": source.captured,
                 "backwards": source.captured-1, "null": now}[invalid]
        return {"rgbd": (stamp, None if invalid == "null" else b"rgb")}

    runtime, lab = make(sensors=fault)
    old = runtime.get_observation()
    runtime.submit_action(move(old, count=4))
    with pytest.raises(ProtocolError):
        runtime.step()
    assert not runtime.is_running() and not runtime.post_action(move(old))
    assert runtime.remaining == lab.read().queued == 0


@pytest.mark.parametrize("fault", ["register", "drop_reply", "late_reply"])
def test_feedback_failure_latches_and_flushes_both_queues(make, fault):
    runtime, lab = make(WholeBodyLab if fault == "register" else DelayedLab)
    runtime.submit_action(move(runtime.get_observation(), count=8))
    obs = runtime.step()
    if fault == "register":
        lab.motor_bus.inject[0, 1] = "drop"
    else:
        setattr(lab, fault, True)
    with pytest.raises(ProtocolError):
        runtime.step()
    assert runtime.state == "FAULT" and runtime.remaining == lab.read().queued == 0
    assert not runtime.post_action(move(obs))
    if fault != "register":
        setattr(lab, fault, False)
    for _ in range(8):
        runtime.poll_stop()
    assert runtime.state == "FAULT" and not any(lab.plant.last_speeds)
    for forbidden in (runtime.arm, runtime.get_observation, runtime.switch_policy):
        with pytest.raises(ProtocolError):
            forbidden()


def test_required_frame_is_rechecked_before_and_after_arming(make):
    waiting, lab = make(start=False, sensors=SingleFrame(), required_sensors={"rgbd": 100})
    waiting.initialize()
    lab.advance(100)
    with pytest.raises(ProtocolError):
        waiting.arm()
    assert not lab.armed and waiting.state == "READY"

    # A delayed ARM advances virtual time by 10 ms. A frame that expired
    # during the handshake must revoke the ARM and never reach a policy.
    delayed, lab = make(DelayedLab, start=False, sensors=SingleFrame(), required_sensors={"rgbd": 10})
    delayed.initialize()
    with pytest.raises(ProtocolError):
        delayed.arm()
    assert delayed.state == "STOPPING" and lab.read().state == "STOP_LATCHED"
    with pytest.raises(ProtocolError):
        delayed.get_observation()


def test_newer_direct_result_supersedes_mail_and_out_of_order_completion(make):
    runtime, _ = make()
    old = runtime.get_observation()
    mid = runtime.step()
    fresh = runtime.step()
    assert runtime.post_action(move(mid, -.01))
    runtime.submit_action(move(fresh, .01, count=3))
    assert not runtime.post_action(move(mid))
    with pytest.raises(ValueError):
        runtime.submit_action(move(old))
    assert runtime.step().anchor[14] == pytest.approx(.01)
    assert runtime.counts["admitted"] == 1 and runtime.counts["rejected"] == 1
    assert runtime.remaining == 2


def undelivered_stop():
    # Lose the outbound request. Losing only the reply would already have
    # cancelled the queued setpoint inside the native controller.
    raise ProtocolError("STOP not delivered")


@pytest.mark.parametrize("port", PORTS)
def test_failed_close_allows_explicit_stop_retry_before_committed_motion(make, monkeypatch, port):
    source = SingleFrame()
    runtime, lab = make(port, sensors=source)
    runtime.submit_action(move(runtime.get_observation(), .02, count=5))
    obs = runtime.step()
    with monkeypatch.context() as link:
        link.setattr(lab, "stop", undelivered_stop)
        with pytest.raises(ProtocolError):
            runtime.close()
    assert runtime.state == "FAULT" and not runtime.post_action(move(obs))
    assert lab.read().state == "ACTIVE" and lab.read().queued == 1
    runtime.stop("retry")
    assert lab.read().state == "STOP_LATCHED" and not lab.read().queued
    runtime.close()
    assert runtime.state == "CLOSED" and source.closed == 1
    lab.advance(20)
    assert lab.read().applied == 0 and not any(lab.plant.last_speeds)


@pytest.mark.parametrize("port", PORTS)
def test_close_retries_undelivered_stop_from_step_fault(make, monkeypatch, port):
    def failed_guard(_):
        raise ProtocolError("guard failed")

    runtime, lab = make(port, guard=failed_guard)
    runtime.submit_action(move(runtime.get_observation(), .02, count=5))
    with monkeypatch.context() as link:
        link.setattr(lab, "stop", undelivered_stop)
        with pytest.raises(ProtocolError, match="guard failed"):
            runtime.step()
    assert runtime.state == "FAULT" and runtime.remaining == 0
    assert lab.read().state == "ACTIVE" and lab.read().queued == 1
    runtime.close()
    assert runtime.state == "CLOSED"
    assert lab.read().state == "STOP_LATCHED" and not lab.read().queued
    lab.advance(20)
    assert lab.read().applied == 0 and not any(lab.plant.last_speeds)


@pytest.mark.parametrize("port", PORTS)
def test_obstacle_appearing_during_final_drain_cancels_future_motion(make, port):
    blocked = False

    def preflight(anchor, points, *, now_ms, anchor_ms):
        if blocked:
            assert anchor_ms == now_ms and points[0].at == now_ms+20
            raise ValueError("collision during drain")

    runtime, lab = make(port, preflight=preflight)
    first = runtime.get_observation()
    ttl = first.now_ms-first.ticket.observed_ms+41+getattr(lab, "final_receipt_ms", 0)
    runtime.submit_action(move(first, .02, ttl_ms=ttl))
    runtime.step()
    assert lab.read().queued == 1
    blocked = True
    with pytest.raises(ValueError, match="collision during drain"):
        runtime.step()
    assert runtime.state == "FAULT" and not lab.read().queued
    lab.advance(20)
    assert lab.read().applied == 0 and not any(lab.plant.last_speeds)
