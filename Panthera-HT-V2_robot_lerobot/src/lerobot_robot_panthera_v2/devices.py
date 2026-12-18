"""LeRobot-facing V2 interfaces. All state and action values are joint radians."""

import json
import logging
import math
import os
import threading
from contextlib import contextmanager
from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.cameras.realsense.configuration_realsense import RealSenseCameraConfig
from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots import Robot, RobotConfig
from lerobot.teleoperators import Teleoperator, TeleoperatorConfig
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .bridge import Bridge, PantheraV2Error

logger = logging.getLogger(__name__)


def _cameras() -> dict[str, CameraConfig]:
    # No hardware discovery during CLI parsing. Explicit --robot.cameras takes precedence.
    mapping = json.loads(os.getenv("HTSTATION_CAMERA_MAPPING", "{}"))
    if not isinstance(mapping, dict) or len(set(map(str, mapping.values()))) != len(mapping):
        raise ValueError("HTSTATION_CAMERA_MAPPING must map camera roles to distinct serial numbers")
    return {
        role: RealSenseCameraConfig(serial_number_or_name=str(serial), width=640, height=480, fps=30)
        for role, serial in mapping.items()
    }


@dataclass(kw_only=True)
class _SDKConfig:
    sdk_root: str | None = None
    sdk_python: str | None = None


@RobotConfig.register_subclass("panthera_v2_follower")
@dataclass(kw_only=True)
class PantheraV2FollowerConfig(RobotConfig, _SDKConfig):
    param_path: str = "robot_param/Follower.yaml"
    cameras: dict[str, CameraConfig] = field(default_factory=_cameras)


@RobotConfig.register_subclass("panthera_v2_dual_follower")
@dataclass(kw_only=True)
class PantheraV2DualFollowerConfig(RobotConfig, _SDKConfig):
    left_param_path: str
    right_param_path: str = "robot_param/Follower.yaml"
    cameras: dict[str, CameraConfig] = field(default_factory=_cameras)


@dataclass(kw_only=True)
class _LeaderConfig(TeleoperatorConfig, _SDKConfig):
    # V2 SDK 5_teleop_control.py: leader measurement -> follower gripper radians.
    gripper_offset: float = 0.39
    gripper_scale: float = 4.5


@TeleoperatorConfig.register_subclass("panthera_v2_leader")
@dataclass(kw_only=True)
class PantheraV2LeaderConfig(_LeaderConfig):
    param_path: str = "robot_param/Leader.yaml"


@TeleoperatorConfig.register_subclass("panthera_v2_dual_leader")
@dataclass(kw_only=True)
class PantheraV2DualLeaderConfig(_LeaderConfig):
    left_param_path: str
    right_param_path: str = "robot_param/Leader.yaml"


class _Device:
    def __init__(self, config):
        super().__init__(config)
        self.config = config
        self._lock = threading.RLock()
        self._leader = isinstance(config, _LeaderConfig)
        self.teaching_mode = False
        self.cameras = {}
        self._error = None
        if self._leader and not all(math.isfinite(x) for x in (config.gripper_offset, config.gripper_scale)):
            raise ValueError("Invalid V2 gripper mapping")
        paths = (
            {"": config.param_path}
            if hasattr(config, "param_path")
            else {"left_": config.left_param_path, "right_": config.right_param_path}
        )
        self._bridge = Bridge(config.sdk_root, config.sdk_python, paths)
        if not self._leader:
            keys = set(self._bridge.names)
            for name, cfg in config.cameras.items():
                streams = [name] if getattr(cfg, "use_rgb", True) else []
                if getattr(cfg, "use_depth", False):
                    streams.append(f"{name}_depth")
                if keys.intersection(streams) or name.endswith(".pos"):
                    raise ValueError(f"Conflicting camera feature: {name}")
                keys.update(streams)
            self.cameras = make_cameras_from_configs(config.cameras)

    @property
    def action_features(self):
        return dict.fromkeys(self._bridge.names, float)

    @property
    def is_connected(self):
        return self._bridge.connected and all(cam.is_connected for cam in self.cameras.values())

    def get_connection_health(self):
        connected = self.is_connected
        error = self._error or self._bridge.error
        return {
            "role": "leader" if self._leader else "follower",
            "status": "good" if connected else "failed" if error else "disconnected",
            "lastError": error,
            "sdk": self._bridge.info["sdk"],
            "driver": self._bridge.info["driver"],
            "motorCount": len(self._bridge.names),
            "cameras": {key: {"connected": cam.is_connected} for key, cam in self.cameras.items()},
        }

    @property
    def is_calibrated(self):
        return True  # Encoder calibration belongs to the V2 SDK, never reset it on connect.

    def calibrate(self):
        logger.info("Use the Panthera V2 SDK for encoder calibration")

    def configure(self):
        pass  # The V2 SDK loads the arm's own YAML at connection time.

    def connect(self, calibrate=True):
        with self._lock:
            if self._bridge.connected:
                raise DeviceAlreadyConnectedError(f"{self} is already connected")
            if self._bridge.has_session:
                self.disconnect()
            self._error = None
            try:
                for camera in self.cameras.values():
                    camera.connect()
                self._bridge.connect(leader=self._leader)
            except BaseException as exc:
                self._error = str(exc)
                self.disconnect()
                raise

    def disconnect(self):
        with self._lock:
            self.teaching_mode = False
            try:
                self._bridge.disconnect()
            finally:
                for name, camera in self.cameras.items():
                    try:
                        if camera.is_connected:
                            camera.disconnect()
                    except Exception:
                        logger.exception("Error disconnecting V2 camera %s", name)

    @contextmanager
    def _active(self):
        with self._lock:
            if not self._bridge.has_session:
                raise DeviceNotConnectedError(f"{self} is disconnected")
            try:
                yield
            except Exception as exc:
                self._error = str(exc)
                try:
                    self.disconnect()
                except Exception:
                    logger.exception("V2 cleanup after fault failed")
                if isinstance(exc, PantheraV2Error):
                    raise
                raise PantheraV2Error(str(exc)) from exc

    def _positions(self):
        return dict(zip(self._bridge.names, self._bridge.request("read"), strict=True))


class PantheraV2Follower(_Device, Robot):
    config_class = PantheraV2FollowerConfig
    name = "panthera_v2_follower"

    @property
    def observation_features(self):
        features = self.action_features
        for key, cfg in self.config.cameras.items():
            if getattr(cfg, "use_rgb", True):
                features[key] = (cfg.height, cfg.width, 3)
            if getattr(cfg, "use_depth", False):
                features[f"{key}_depth"] = (cfg.height, cfg.width, 1)
        return features

    def get_observation(self):
        with self._active():
            obs = self._positions()
            for key, cam in self.cameras.items():
                cfg = self.config.cameras[key]
                if getattr(cfg, "use_rgb", True):
                    obs[key] = cam.async_read()
                if getattr(cfg, "use_depth", False):
                    depth = cam.async_read_depth()
                    obs[f"{key}_depth"] = depth[..., None] if depth.ndim == 2 else depth
            return obs

    def send_action(self, action):
        with self._active():
            if set(action) != set(self._bridge.names):
                raise ValueError(f"Expected a complete V2 action with keys {self._bridge.names}")
            ordered = {key: float(action[key]) for key in self._bridge.names}
            if not all(map(math.isfinite, ordered.values())):
                raise ValueError("Non-finite V2 action")
            if not self.teaching_mode:
                self._bridge.request("write", values=list(ordered.values()))
            return ordered

    def _teach(self, enabled):
        with self._active():
            self._bridge.request("teach", enabled=enabled)
            self.teaching_mode = enabled

    def enable_teaching_mode(self):
        self._teach(True)

    def disable_teaching_mode(self):
        self._teach(False)


class PantheraV2DualFollower(PantheraV2Follower):
    config_class = PantheraV2DualFollowerConfig
    name = "panthera_v2_dual_follower"


class PantheraV2Leader(_Device, Teleoperator):
    config_class = PantheraV2LeaderConfig
    name = "panthera_v2_leader"

    @property
    def feedback_features(self):
        return {}

    def send_feedback(self, feedback):
        pass  # No bilateral force feedback.

    def get_action(self):
        with self._active():
            action = self._positions()
            for side, arm in self._bridge.info["arms"].items():
                if "gripper" in arm["names"]:
                    key = f"{side}gripper.pos"
                    action[key] = (action[key] + self.config.gripper_offset) * self.config.gripper_scale
            return action


class PantheraV2DualLeader(PantheraV2Leader):
    config_class = PantheraV2DualLeaderConfig
    name = "panthera_v2_dual_leader"
