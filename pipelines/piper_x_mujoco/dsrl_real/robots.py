"""Offline and Piper robots with the same episode-facing interface."""
from dataclasses import asdict, dataclass
from importlib.util import module_from_spec, spec_from_file_location
import json
import logging
import math
import sys
from pathlib import Path
import os
import time

import numpy as np

class FakeRobot:
    def __init__(self,dataset):
        self.data=dataset
        self.ep=0
        self.i=0
        self.status={}
        self.scene=None

    def reset(self,position,episode):
        self.ep=sorted(self.data.episodes)[episode%len(self.data.episodes)]
        self.i=0
        self.t=time.monotonic()
        return self.observe()
    def observe(self):
        return self.data.observation(self.ep,self.i)
    def state(self):
        return self.data.episodes[self.ep][0][self.i]
    def send_action(self,a):
        self.i=min(self.i+1,len(self.data.episodes[self.ep][0])-1)
        # The fake source ticks at recording rate, no actual action other than reading a demo.
        return np.asarray(a,dtype=np.float32)
    def clock(self): return time.monotonic()-self.t
    def hold_still(self): pass
    def return_home(self, keys): pass
    def close(self): pass
    def tip_z(self,state):
        if self.scene is None:
            import mujoco as mj
            from .survey import ROOT,fingers,fk
            m=mj.MjModel.from_xml_path(str(ROOT/"mujoco/scenes/single_arm_tray.xml"))
            self.scene=m,mj.MjData(m),fingers(m),fk
        m,d,g,fk=self.scene
        return float(fk(m,d,state,g)[0][2])

class SimRobot:
    def __init__(self,home):
        from .replay_tray import ReplayEnv, tray_geometry, fingers, scene_for_goal, joint_adr
        from envs.grasp_env import LIMITS_DEG, GRIPPER_MAX_M
        os.environ["SCENE"]=scene_for_goal("tray",True)
        self.env=ReplayEnv()
        self.home=np.array(home,dtype=np.float32)
        self.m,self.d=self.env.m,self.env.d
        self.goal=tray_geometry(self.m)
        self.groups=fingers(self.m)
        self.gripmax=GRIPPER_MAX_M
        self.limits=np.array(LIMITS_DEG)
        self.adrs=[joint_adr(self.m,f"joint{j}{s}") for s in ("_R","") for j in range(1,7)]
        self.gadrs=[joint_adr(self.m,f"gripper{s}") for s in ("_R","")]

    def reset(self,position,episode):
        from .replay_tray import spawn,TrayPlacement
        spawn(self.env,self.home,position.xy,position.yaw_deg)
        self.status={}
        self.judge=TrayPlacement(self.m,self.goal)
        self.picked=False
        self.tipped=False
        self.steps=0
        return self.observe()

    def state(self):
        q=np.zeros(14,np.float32)
        rad=self.d.qpos[self.adrs].reshape(2,6)
        lo,hi=self.limits.T
        vals=((np.degrees(rad)-lo)/(hi-lo))*200-100
        q[:6]=vals[0]; q[7:13]=vals[1]
        q[[6,13]]=self.d.qpos[self.gadrs]/self.gripmax*100
        return q

    def observe(self):
        return dict(images=self.env.render(),state=self.state(),task="整理桌面")

    def send_action(self,a):
        import mujoco as mj
        from .replay_tray import assess
        action=np.clip(a,-100,100).astype(np.float32)
        action[[6,13]]=np.clip(action[[6,13]],0,100)
        self.env.step(action)
        mj.mj_forward(self.m,self.d)
        if not np.isfinite(self.d.qpos).all(): raise RuntimeError("Nonfinite simulator state")
        self.status,_,_=assess(self.m,self.d,self.groups,self.goal,self.judge)
        self.picked|=bool(self.status["picked"]); self.tipped|=bool(self.status["on_tray_tilted"])
        self.steps+=1
        return action

    def tip_z(self,state):
        return float(np.mean([self.d.geom_xpos[g,2].mean() for g in self.groups]))
    def clock(self): return self.steps/30.
    def hold_still(self): pass  # physics is advanced only by send_action().
    def return_home(self, keys): pass
    def close(self): self.env.close()


LOG = logging.getLogger(__name__)
PIPER_KEYS = tuple(f"{side}_{motor}.pos" for side in ("left", "right")
                   for motor in (*(f"joint{i}" for i in range(1, 7)), "gripper"))
PIPER_CAMERAS = ("top", "left_wrist", "right_wrist")
NATIVE_MIN = np.array([-100.] * 6 + [0.])  # one arm; gripper is 0..100
PIPER_HZ = 30
DEFAULT_LIMITS = Path(__file__).with_name("piper_1124_limits.json")


@dataclass(frozen=True)
class PiperConfig:
    robot_id: str = "piper_rollout"
    left_port: str = "can_follower1"
    right_port: str = "can_follower2"
    speed_pct: int = 50
    max_relative_target: float = 4.0
    slew_limit: float = 6.0
    smoothing_alpha: float = 0.4
    park_on_connect: bool = False
    mode_ctrl_every_n: int = 0
    gripper_effort: int = 1000
    top_serial: str = "CP2C863001B6"
    left_wrist_serial: str = "CV2F861000LH"
    right_wrist_serial: str = "CV2C86100192"
    camera_width: int = 640
    camera_height: int = 480
    camera_fps: int = 30
    camera_fourcc: str = "MJPG"
    image_unit: str = "float"
    camera_resolver: str = str(Path.home() / "lerobot_piper_local/scripts/piper_record.py")
    max_delta: float = 3.0
    joint_limits: str = str(DEFAULT_LIMITS)

    def __post_init__(self):
        if not (0 <= self.speed_pct <= 100 and self.mode_ctrl_every_n >= 0
                and 0 <= self.gripper_effort <= 5000):
            raise ValueError("Invalid Piper speed, mode refresh interval or gripper effort")
        if not all(math.isfinite(v) and v > 0
                   for v in (self.max_relative_target, self.slew_limit, self.max_delta)):
            raise ValueError("Piper target and delta limits must be positive and finite")
        if not 0 < self.smoothing_alpha <= 1 or self.image_unit not in {"float", "uint8"}:
            raise ValueError("Invalid Piper smoothing alpha or image unit")
        if (min(self.camera_width, self.camera_height, self.camera_fps) <= 0
                or len(self.camera_fourcc) != 4):
            raise ValueError("Invalid Piper camera size, FPS or fourcc")
        if not all((self.left_port, self.right_port, self.robot_id, *self.serials.values())):
            raise ValueError("Missing Piper port, ID or camera serial")
        if self.left_port == self.right_port or len(set(self.serials.values())) != 3:
            raise ValueError("Piper ports and camera serials must be distinct")

    @property
    def serials(self):
        return {key: getattr(self, f"{key}_serial") for key in PIPER_CAMERAS}


def piper_arguments(parser):
    import argparse

    defaults = PiperConfig()
    group = parser.add_argument_group("Piper hardware and guard settings")
    for name, default in asdict(defaults).items():
        flag = "--" + name.replace("_", "-")
        if type(default) is bool:
            group.add_argument(flag, action=argparse.BooleanOptionalAction, default=default,
                               help=f"Piper {name} (default: {default})")
        else:
            group.add_argument(flag, type=type(default), default=default,
                               help=f"Piper {name} (default: {default})")
    group.add_argument("--dry-run", action="store_true", help="Print Piper config; never open CAN or cameras")


def piper_config(args):
    return PiperConfig(**{key: getattr(args, key) for key in PiperConfig.__dataclass_fields__})


class PiperEpisodeFault(RuntimeError):
    """The arm is held; no further policy actions are allowed in this episode."""


def _open_piper(cfg):
    # Do not import even the plugin config on hosts without the Thor packages.
    try:
        from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
        from lerobot_piper_local.bimanual import BiPiperFollower, BiPiperFollowerConfig
        from lerobot_piper_local.follower_speed import PiperFollowerSpeedConfig
    except ImportError as exc:
        raise RuntimeError(f"Piper requires the Thor lr environment, lerobot_piper_local, "
                           f"lerobot_robot_piper and piper_sdk (import failed: {exc})") from exc

    path = Path(cfg.camera_resolver).expanduser()
    if not path.is_file():
        raise RuntimeError(f"Existing Piper camera resolver not found: {path}; set --camera-resolver")
    name = "_dsrl_piper_record"
    spec = spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot import the camera resolver: {path}")
    resolver = module_from_spec(spec)
    sys.modules[name] = resolver
    try:
        spec.loader.exec_module(resolver)
    finally:
        sys.modules.pop(name, None)

    cameras = {}
    for role, serial in cfg.serials.items():
        probe, err = resolver.resolve_camera(role, serial, cfg.camera_width, cfg.camera_height,
                                              cfg.camera_fps, cfg.camera_fourcc)
        if probe is None:
            raise RuntimeError(f"Piper camera {role} ({serial}): {err}")
        if (probe.width, probe.height, probe.fourcc) != (
                cfg.camera_width, cfg.camera_height, cfg.camera_fourcc):
            raise RuntimeError(f"Piper camera {role} negotiated unexpected format: {probe}")
        cameras[role] = OpenCVCameraConfig(index_or_path=Path(probe.node), color_mode="rgb",
                                            width=cfg.camera_width, height=cfg.camera_height,
                                            fps=cfg.camera_fps, fourcc=cfg.camera_fourcc)

    def arm(port, role):
        return PiperFollowerSpeedConfig(
            port=port, cameras={"wrist": cameras[role]}, speed_pct=cfg.speed_pct,
            park_on_connect=cfg.park_on_connect, mode_ctrl_every_n=cfg.mode_ctrl_every_n,
            max_relative_target=cfg.max_relative_target, slew_limit=cfg.slew_limit,
            smoothing_alpha=cfg.smoothing_alpha, gripper_effort=cfg.gripper_effort,
            disable_torque_on_disconnect=False,
        )

    return BiPiperFollower(BiPiperFollowerConfig(
        id=cfg.robot_id, left_arm_config=arm(cfg.left_port, "left_wrist"),
        right_arm_config=arm(cfg.right_port, "right_wrist"), cameras={"top": cameras["top"]},
    ))


class PiperRobot:
    """Positions in Piper normalized units. Images passed upstream as RGB uint8."""

    def __init__(self, config=None, *, _robot=None):
        self.config = config or PiperConfig()
        self._robot = _robot
        self._injected = _robot is not None
        self._connected = False
        self._held = True
        self._state = self._last_obs = self._last_target = self._idle = None
        self._fault = None
        self.hold_failed = False
        self._return = None
        self._return_send_uncertain = False
        self._drift_warning = False
        self._t = time.monotonic()
        self.status = {}
        path = Path(self.config.joint_limits).expanduser()
        limits = json.loads(path.read_text())
        if limits["joint_keys"] != list(PIPER_KEYS[:6] + PIPER_KEYS[7:13]):
            raise ValueError(f"Unexpected Piper joint order in {path}")
        bounds = np.asarray([limits["lower"], limits["upper"]], dtype=np.float64)
        if (bounds.shape != (2, 12) or not np.isfinite(bounds).all()
                or (bounds[0] > bounds[1]).any() or (np.abs(bounds) > 100).any()):
            raise ValueError(f"Invalid Piper limits in {path}")
        self._low, self._high = bounds[:, :6]
        self._guard_source = limits["dataset"]

    def configure_return(self, home_json, max_delta, calibration):
        from .piper_return import PiperReturn

        self._return = PiperReturn(self, home_json, max_delta, calibration)

    def return_home(self, keys):
        if self._return is not None:
            return self._return.run(keys)

    def description(self):
        return {**asdict(self.config), "robot_type": "bi_piper_follower", "control_hz": PIPER_HZ,
                "camera_color": "rgb", "camera_nodes": "resolved by serial only when connecting",
                "disable_torque_on_disconnect": False, "active_keys": list(PIPER_KEYS[:7]),
                "locked_keys": list(PIPER_KEYS[7:]), "idle_alarm_delta": 2.0,
                "observation_failure_limit": 3, "limit_dataset": self._guard_source,
                "active_joint_bounds": dict(zip(PIPER_KEYS[:6], zip(self._low, self._high))),
                "hardware_connected": self._connected and not self._injected,
                "automatic_grasp_detection": False}

    def connect(self):
        if self._connected:
            return
        if self._robot is None:
            self._robot = _open_piper(self.config)
            os.environ["PIPER_IMAGE_UNIT"] = self.config.image_unit
        try:
            self._robot.connect()
        except BaseException:
            # The bimanual wrapper can fail after opening just one bus/camera.
            for name in ("left_arm", "right_arm"):
                arm = getattr(self._robot, name, None)
                if getattr(getattr(arm, "bus", None), "is_connected", False):
                    try:
                        arm.disconnect(disable_torque=False)
                    except Exception:
                        LOG.exception("Piper partial-connect cleanup failed for %s", name)
            raise
        self._connected = True

    @staticmethod
    def _positions(obs):
        state = np.asarray([float(obs[k]) for k in PIPER_KEYS], dtype=np.float32)
        if (not np.isfinite(state).all() or (state < np.tile(NATIVE_MIN, 2)).any()
                or (state > 100).any()):
            raise ValueError("Invalid Piper normalized positions")
        return state

    def _retry(self, read):
        if not self._connected:
            raise RuntimeError("Piper is not connected; dry-run has no hardware")
        if self._fault is not None:
            raise PiperEpisodeFault(self._fault)
        for attempt in range(1, 4):
            try:
                return read()
            except Exception as exc:
                LOG.warning("Piper observation failed (%d/3): %s", attempt, exc)
                if attempt == 3:
                    self._abort("Three consecutive Piper observation failures", exc)
                time.sleep(1 / PIPER_HZ)

    def _abort(self, reason, cause=None):
        self._fault = reason
        self.hold()
        raise PiperEpisodeFault(reason) from cause

    def _sample_full(self):
        raw = self._robot.get_observation()
        state = self._positions(raw)
        images = {}
        for name in PIPER_CAMERAS:
            rgb = np.asarray(raw[name])
            if rgb.shape != (self.config.camera_height, self.config.camera_width, 3):
                raise ValueError(f"Unexpected Piper {name} image shape {rgb.shape}")
            if rgb.dtype == np.float32:
                if not np.isfinite(rgb).all() or rgb.min() < 0 or rgb.max() > 1:
                    raise ValueError(f"Invalid normalized Piper {name} pixels")
                rgb = np.rint(rgb * 255).astype(np.uint8)
            elif rgb.dtype != np.uint8:
                raise ValueError(f"Unexpected Piper {name} pixel dtype {rgb.dtype}")
            images[name] = rgb.copy()
        return dict(images=images, state=state, task="整理桌面")

    def get_observation(self):
        obs = self._retry(self._sample_full)
        self._last_obs = obs
        self._update_state(obs["state"])
        return obs

    observe = get_observation

    def _update_state(self, state):
        self._state = state.copy()
        if self._idle is None:
            return
        delta = np.abs(self._state[7:] - self._idle)
        drifting = bool((delta > 2).any())
        if drifting and not self._drift_warning:
            LOG.warning("Piper locked arm >2 normalized points from starting position: %s",
                        {k: round(float(d), 3) for k, d in zip(PIPER_KEYS[7:], delta) if d > 2})
        self._drift_warning = drifting

    def _read_state(self):
        def read():
            if self._injected:
                return self._positions(self._robot.get_observation())
            # The same state source as get_observation, without waiting for three camera frames.
            state = {f"{side}_{motor}.pos": x for side in ("left", "right")
                     for motor, x in getattr(self._robot, f"{side}_arm").bus.get_action().items()}
            return self._positions(state)

        self._update_state(self._retry(read))

    def reset(self, position, episode):
        if self.hold_failed:
            raise PiperEpisodeFault("Previous Piper hold failed; cannot start another episode")
        self._fault = self._last_obs = self._last_target = self._idle = None
        self._drift_warning = False
        self._held = True
        self._t = time.monotonic()
        obs = self.get_observation()
        self._idle = obs["state"][7:].copy()
        self._last_target = obs["state"].copy()
        if self._return is not None:
            self._return.reset(self._last_target)
        self._held = False
        return obs

    def state(self):
        return self._state.copy()

    def last_observation(self):
        return self._last_obs

    def tip_z(self, state):
        # No offline-confirmed physical FK / height source. Do not fabricate a grasp event.
        return None

    def clock(self):
        return time.monotonic() - self._t

    def send_action(self, action):
        if self._held or self._fault:
            raise PiperEpisodeFault(self._fault or "Piper is held; start a new episode first")
        v = np.asarray(action, dtype=np.float64)
        if v.shape != (14,) or not np.isfinite(v).all():
            self._abort("Expected 14 finite Piper target positions")
        prev = self._last_target[:7]
        delta = self.config.max_delta
        j = v[:6]
        outside = (j < self._low) | (j > self._high)
        if outside.any():
            LOG.warning("Clipping Piper target to 1124-100 guard: %s",
                        {k: round(float(x), 3) for k, x, b in zip(PIPER_KEYS[:6], j, outside) if b})
        low = np.maximum(np.r_[self._low, 0.], prev - delta)
        high = np.minimum(np.r_[self._high, 100.], prev + delta)
        if (low > high).any():
            self._abort("Starting Piper target too far outside data guard; cannot return within one limited step")
        cmd = np.r_[np.clip(v[:7], low, high), self._idle]
        try:
            applied = self._positions(self._robot.send_action(dict(zip(PIPER_KEYS, map(float, cmd)))))
        except Exception as exc:
            self._abort("Piper command failed; held without sending another policy command", exc)
        self._last_target = applied
        if self._return is not None:
            self._return.path.append(applied[:6].copy())
        return applied.copy()

    def send_chunk(self, actions, n_exec, *, poll=None, on_step=None):
        actions = np.asarray(actions)
        if actions.ndim != 2 or actions.shape[1] != 14 or not 0 <= n_exec <= len(actions):
            raise ValueError("Expected a (steps,14) action matrix and valid execution count")
        period = 1 / PIPER_HZ
        due = time.monotonic()
        applied = []

        def check_stop():
            if poll is not None:
                event = poll()
                if event is not None:
                    self.hold()
                    return event
            return None

        for a in actions[:n_exec]:
            event = check_stop()
            if event is not None:
                return applied, event
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            event = check_stop()
            if event is not None:
                return applied, event
            previous = self.state()
            sent = self.send_action(a)
            applied.append(sent)
            if on_step is not None:
                on_step(previous, sent)
            event = check_stop()
            if event is not None:
                return applied, event
            self._read_state()
            due += period
            now = time.monotonic()
            if now > due:  # Skip elapsed slots rather than issue a burst of catch-up commands.
                due += (math.floor((now - due) / period) + 1) * period
        if n_exec:
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        return applied, check_stop()

    def hold(self):
        if self._held:
            return
        self._held = True
        if self._injected or self._last_target is None:
            return
        for i, side in enumerate(("left", "right")):
            arm = getattr(self._robot, f"{side}_arm")
            if getattr(arm, "_use_mit", False):
                # Streaming torque mode needs a position-hold command. This sends no gripper command.
                target = dict(zip((f"joint{k}" for k in range(1, 7)),
                                  map(float, self._last_target[i * 7:i * 7 + 6])))
                try:
                    arm.bus.hold_position(target, is_conv=True)
                except Exception as exc:
                    self._fault = f"Piper {side} hold failed: {exc}"
                    self.hold_failed = True
                    LOG.error(self._fault, exc_info=True)
        # Ordinary position mode already retains its last goal and gripper command.

    hold_still = hold

    def close(self):
        if self._connected:
            try:
                self.hold()
            finally:
                self._robot.disconnect()  # follower default disable_torque=False, as in the launcher
                self._connected = False
