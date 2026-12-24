from dataclasses import replace

import pytest

from so101_arm_bridge.wire import ProtocolError
from tools.lib.sim_runtime import create_simulator
from tools.run.simulate_robot import predict, run_policy
from test_robot_runtime import library  # noqa: F401


@pytest.mark.parametrize("hz", [5, 10, 25, 50])
def test_policy_entrypoint_replays_delayed_inference(library, hz):
    with create_simulator(library=library) as runtime:
        result = run_policy(runtime, predict, cycles=50, hz=hz, delay_ms=20)
        assert result["state"] == "STOPPED" and result["reason"] == "episode_complete"
        assert result["counts"]["admitted"] == min(hz, 49)
        assert result["counts"]["cycles"] == 50
        assert runtime._lab.read().queued == 0


def test_late_first_inference_does_not_extend_deadline(library):
    with create_simulator(library=library) as runtime:
        result = run_policy(runtime, predict, cycles=50, delay_ms=500)
        assert result["reason"] == "policy_timeout" and result["state"] == "STOPPED"
        assert runtime.counts["admitted"] == 0


def test_plugin_cannot_reuse_another_observation(library):
    def wrong(obs):
        return replace(predict(obs), ticket=replace(obs.ticket, sample=0))

    with create_simulator(library=library) as runtime:
        with pytest.raises(ProtocolError):
            run_policy(runtime, wrong, cycles=50)
        assert runtime.state == "STOPPING" and runtime._lab.read().queued == 0


@pytest.mark.parametrize("kw", [dict(hz=15), dict(delay_ms=-20), dict(delay_ms=15), dict(cycles=0)])
def test_invalid_clock_configuration_rejected_before_arm(library, kw):
    with create_simulator(library=library) as runtime:
        with pytest.raises(ValueError):
            run_policy(runtime, predict, **{"cycles": 50, **kw})
        assert runtime.state == "NEW"


def test_no_mixing_physics_flags_into_register_fixture(library):
    for options in (dict(backend="hardware"), dict(bench=True), dict(sensors=True),
                    dict(scene="scene.xml"), dict(required_sensors={"lidar": 400}), dict(boot=False)):
        with pytest.raises(ValueError):
            create_simulator(library=library, **options)
