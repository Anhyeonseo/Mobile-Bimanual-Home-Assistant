"""Build one offline robot session. Only the physics backend imports MuJoCo."""
from __future__ import annotations

from functools import partial
from pathlib import Path

from so101_arm_bridge.action_adapter import ActionAdapter
from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.robot_runtime import RobotRuntime
from so101_arm_bridge.whole_body_sil import WholeBodyLab, VirtualPlant
from .executor_timing import DelayedLab
from .feedback_bus import RegisterBus
from .realism import Realism
from .sil_build import ControllerMode

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "config/robot/g474_orin.json"
LAYOUT = ROOT / "config/home_assistant/s4_base.nominal.json"

# Public paths used by older standalone trials.
LIBRARY = ControllerMode.STANDARD.library
DAMPED_LIBRARY = ControllerMode.DAMPED.library
PARITY_LIBRARY = ControllerMode.PARITY.library


def _physics_lab(make_lab, scene, *, bench, realism, parity):
    import mujoco as mj
    from .feedback_physics import PhysicsBus
    from .realism_io import EffortBus, place_base
    from .upgrade_trials import CompliantPlant

    model = mj.MjModel.from_xml_path(str(scene))

    def plant_factory(profile, geometry):
        plant = CompliantPlant(profile, geometry, model, bench=bench, realism=realism, parity=parity)
        place_base(plant, realism)
        return plant

    noisy = realism.load_sigma_counts or realism.current_sigma_counts
    bus = EffortBus(realism) if noisy else PhysicsBus()
    return make_lab(motor_bus=bus, plant_factory=plant_factory)


def _create_lab(backend, make_lab, *, scene, sensors, bench, realism, parity, measured_guard=None):
    if backend == "registers":
        if sensors or bench or scene is not None or realism != Realism(seed=realism.seed):
            raise ValueError("scene, sensor and realism options require mujoco")
        plant = partial(VirtualPlant, parity=parity)
        return make_lab(motor_bus=RegisterBus(), plant_factory=plant), None

    if backend != "mujoco":
        raise ValueError("simulation backend must be registers or mujoco")
    if scene is None:
        raise ValueError("supply the upgraded MuJoCo scene.xml")
    from .sim_collision import CollisionCheck

    lab = _physics_lab(make_lab, scene, bench=bench, realism=realism, parity=parity)
    if measured_guard is not None:
        lab.plant.use_nominal_limits()
        return lab, measured_guard
    return lab, CollisionCheck(lab.plant)


def create_simulator(backend="registers", *, scene=None, library=None, delayed=True,
                     sensors=False, required_sensors=None, bench=False, boot=1,
                     guard=None, timeout_ms=320, events=None, realism=None, controller="standard",
                     measured_guard=None):
    """Return an uninitialized RobotRuntime with no hardware transport.

    The register backend is the fast timing fixture. MuJoCo requires the
    upgraded scene and always checks geometry before sending motion.
    With measured_guard, use only observations and its configured geometry
    for preflight. The default still uses the legacy simulation oracle.
    """
    if realism is None:
        realism = Realism()
    if type(realism) is not Realism:
        raise ValueError("expected a Realism profile")
    try:
        mode = ControllerMode(controller)
    except ValueError:
        raise ValueError("expected standard, damped or parity controller") from None
    if measured_guard is not None:
        if backend != "mujoco" or not mode.parity:
            raise ValueError("measured guard requires parity MuJoCo")
        from .step6_guard import MeasuredCollision
        if not isinstance(measured_guard, MeasuredCollision):
            raise ValueError("expected MeasuredCollision")
    profile = load_profile(PROFILE)
    if type(boot) is not int or not 1 <= boot < 2**32:
        raise ValueError("positive 32-bit boot required")
    if any(type(flag) is not bool for flag in (delayed, sensors, bench)):
        raise ValueError("expected explicit simulation flags")
    if required_sensors and not sensors:
        raise ValueError("enable the camera and lidar before requiring their observations")

    controller_factory = mode.library if library is None else library
    make_lab = partial(DelayedLab if delayed else WholeBodyLab,
                       profile, controller_factory, LAYOUT, events=events, boot=boot)
    lab, preflight = _create_lab(backend, make_lab, scene=scene, sensors=sensors,
                                 bench=bench, realism=realism, parity=mode.parity,
                                 measured_guard=measured_guard)
    # Each wrapper owns its source. Until RobotRuntime takes ownership, close
    # the outermost constructed wrapper if any initialization step fails.
    source = None
    try:
        if sensors:
            from .sim_sensors import SimSensors
            source = SimSensors(lab.plant, realism=realism, measured_lidar=measured_guard is not None)
            if realism.rgbd_delay_ms or realism.lidar_delay_ms:
                from .realism_io import SensorDelivery
                source = SensorDelivery(source, realism)
                source.prime(lab)
            if mode.parity and required_sensors and "lidar" in required_sensors:
                from .parity_travel import TravelCheck
                source = TravelCheck(source, preflight, required_sensors["lidar"])
                preflight = source.preflight
        from .action_ik import OfflineIK
        return RobotRuntime(
            lab, adapter=ActionAdapter(OfflineIK()), guard=guard, preflight=preflight,
            sensors=source, required_sensors=required_sensors, timeout_ms=timeout_ms,
            damped_drive=mode.damped, parity=mode.parity,
            observe_preflight=measured_guard.observe if measured_guard is not None else None,
        )
    except BaseException:
        if source is not None:
            source.close()
        raise
