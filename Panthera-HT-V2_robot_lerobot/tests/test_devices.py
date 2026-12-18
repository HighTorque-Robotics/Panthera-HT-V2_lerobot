"""Hardware-independent LeRobot contract tests. No vendor files required."""

from unittest.mock import Mock

import numpy as np
import pytest
from lerobot.cameras.realsense.configuration_realsense import RealSenseCameraConfig
from lerobot_robot_panthera_v2 import devices
from lerobot_robot_panthera_v2.bridge import PantheraV2Error


@pytest.fixture
def follower(tmp_path, monkeypatch):
    bridge = Mock(names=["joint1.pos", "joint2.pos"], info={"sdk": "2.0.0", "driver": "6.1.1"}, error=None)
    bridge.connected = bridge.has_session = False

    def session(active):
        bridge.connected = bridge.has_session = active

    bridge.connect.side_effect = lambda leader: session(True)
    bridge.disconnect.side_effect = lambda: session(False)
    bridge.request.return_value = [0.1, 0.2]
    monkeypatch.setattr(devices, "Bridge", lambda *args: bridge)
    cam = Mock(is_connected=False)
    cam.connect.side_effect = lambda: setattr(cam, "is_connected", True)
    cam.disconnect.side_effect = lambda: setattr(cam, "is_connected", False)
    cam.async_read.return_value = np.zeros((48, 64, 3), dtype=np.uint8)
    cam.async_read_depth.return_value = np.zeros((48, 64), dtype=np.uint16)
    monkeypatch.setattr(devices, "make_cameras_from_configs", lambda configs: {"front": cam})
    cfg = RealSenseCameraConfig(serial_number_or_name="fake", width=64, height=48, fps=30, use_depth=True)
    bot = devices.PantheraV2Follower(
        devices.PantheraV2FollowerConfig(calibration_dir=tmp_path, cameras={"front": cfg})
    )
    with bot:
        yield bot, bridge, cam


def test_rgb_depth_and_camera_failure(follower):
    robot, bridge, camera = follower
    obs = robot.get_observation()
    assert set(obs) == set(robot.observation_features)
    assert obs["front"].shape == (48, 64, 3)
    assert obs["front_depth"].shape == (48, 64, 1)
    assert obs["front_depth"].dtype == np.uint16
    camera.async_read_depth.side_effect = TimeoutError("depth timeout")
    with pytest.raises(PantheraV2Error, match="depth timeout"):
        robot.get_observation()
    assert robot.get_connection_health()["status"] == "failed"
    bridge.disconnect.assert_called_once()
    camera.disconnect.assert_called_once()


@pytest.mark.parametrize("action", [{"joint1.pos": 0.2}, {"joint1.pos": 0, "joint2.pos": np.nan}])
def test_bad_action_never_reaches_worker(follower, action):
    robot, bridge, camera = follower
    with pytest.raises(PantheraV2Error):
        robot.send_action(action)
    bridge.request.assert_not_called()
    assert not camera.is_connected
    assert not robot.is_connected
