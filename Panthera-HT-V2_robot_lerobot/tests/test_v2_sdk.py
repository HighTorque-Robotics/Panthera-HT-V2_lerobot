"""Optional SDK-in-the-loop tests. No real Robot constructor or camera discovery."""

import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import yaml
from lerobot.robots import make_robot_from_config
from lerobot.teleoperators import make_teleoperator_from_config
from lerobot.utils.errors import DeviceNotConnectedError
from lerobot.utils.feature_utils import build_dataset_frame, hw_to_dataset_features
from lerobot_robot_panthera_v2 import (
    PantheraV2DualFollowerConfig,
    PantheraV2DualLeaderConfig,
    PantheraV2FollowerConfig,
    PantheraV2LeaderConfig,
)
from lerobot_robot_panthera_v2.bridge import Bridge, PantheraV2Error

SDK = Path(os.getenv("PANTHERA_V2_SDK_ROOT", Path(__file__).resolve().parents[3] / "Panthera-HT-V2_SDK"))
PYTHON = Path(os.getenv("PANTHERA_V2_PYTHON", sys.executable))
pytestmark = pytest.mark.skipif(
    not (SDK.is_dir() and PYTHON.is_file()), reason="requires the isolated V2 SDK"
)
NAMES = [f"joint{i}.pos" for i in range(1, 7)] + ["gripper.pos"]


@pytest.fixture(autouse=True)
def isolate(tmp_path, monkeypatch):
    monkeypatch.setattr(Bridge, "worker", Path(__file__).with_name("mock_motor_worker.py"))
    monkeypatch.setenv("TEST_PANTHERA_OUTPUT", str(tmp_path))
    monkeypatch.setenv("PANTHERA_V2_SDK_ROOT", str(SDK))
    monkeypatch.setenv("PANTHERA_SDK_ROOT", str(tmp_path / "not-the-sdk"))
    monkeypatch.delenv("HTSTATION_CAMERA_MAPPING", raising=False)


def events(root, port=1):
    return [json.loads(line) for line in (root / f"port-{port}.log").read_text().splitlines()]


def config(root, port, *, grip=True, leader=False):
    base = SDK / "panthera_python/robot_param"
    yaml_path = base / ("Leader.yaml" if leader else "Follower.yaml")
    cfg = yaml.safe_load(yaml_path.read_text())
    cfg["urdf"]["file_path"] = str((base / cfg["urdf"]["file_path"]).resolve())
    cfg["robot"]["gripper_installed"] = grip
    motor = yaml.safe_load((base / cfg["robot"]["param_file"]).read_text())
    motor["robot"]["canport"]["canport_1"]["canport_id"] = port
    # Display names have no relation to the URDF order in V2.
    for i, item in enumerate(motor["robot"]["canport"]["canport_1"]["motor"].values()):
        item["name"] = f"display_{7 - i}"
    motor_path = root / f"motors-{port}.yaml"
    motor_path.write_text(yaml.safe_dump(motor, sort_keys=False))
    cfg["robot"]["param_file"] = str(motor_path)
    path = root / f"arm-{port}.yaml"
    path.write_text(yaml.safe_dump(cfg))
    return str(path)


def test_teleop_and_teaching_round_trip(tmp_path):
    follower = make_robot_from_config(PantheraV2FollowerConfig(calibration_dir=tmp_path))
    leader = make_teleoperator_from_config(PantheraV2LeaderConfig(calibration_dir=tmp_path))
    assert list(leader.action_features) == list(follower.action_features) == NAMES
    assert not list(tmp_path.glob("*.log"))  # feature discovery did not instantiate the SDK Robot
    with leader, follower:
        obs = follower.get_observation()
        action = leader.get_action()
        assert action["gripper.pos"] == pytest.approx(0.9)
        assert obs["gripper.pos"] == pytest.approx(0.65)
        action["joint1.pos"] = 0.14
        sent = follower.send_action(dict(reversed(action.items())))
        assert sent == action
        features = hw_to_dataset_features(follower.action_features, "action")
        frame = build_dataset_frame(features, sent, "action")
        np.testing.assert_allclose(frame["action"], list(action.values()))
        follower.enable_teaching_mode()
        assert follower.send_action(obs) == obs
        follower.disable_teaching_mode()
        assert follower.get_connection_health()["driver"] == "6.1.1"
    follower.disconnect()
    records = events(tmp_path)
    writes = [event["commands"] for event in records if event["event"] == "write"]
    assert [cmd[0] for cmd in writes[0]] == list(obs.values())  # no zero-pose movement on connect
    follow = next(p for p in writes if p[0][0] == 0.14)
    assert [cmd[0] for cmd in follow] == list(action.values())
    cfg = yaml.safe_load((SDK / "panthera_python/robot_param/Follower.yaml").read_text())
    assert [cmd[3] for cmd in follow] == [*cfg["control"]["kp"], cfg["control"]["gripper_kp"]]
    assert any(all(cmd[3:] == [0, 0] for cmd in packet) for packet in writes)
    assert writes[-1][0][0] == obs["joint1.pos"]
    for port in [1, 2]:
        assert events(tmp_path, port)[-1]["event"] == "brake"
    with pytest.raises(DeviceNotConnectedError):
        follower.send_action(action)


def test_dual_without_left_gripper(tmp_path):
    robot = make_robot_from_config(
        PantheraV2DualFollowerConfig(
            calibration_dir=tmp_path,
            left_param_path=config(tmp_path, 3, grip=False),
        )
    )
    leader = make_teleoperator_from_config(
        PantheraV2DualLeaderConfig(
            calibration_dir=tmp_path,
            left_param_path=config(tmp_path, 4, grip=False, leader=True),
        )
    )
    names = ["left_" + n for n in NAMES[:-1]] + ["right_" + n for n in NAMES]
    assert list(leader.action_features) == list(robot.action_features) == names
    with leader, robot:
        assert list(robot.get_observation()) == names
        action = leader.get_action()
        action.update({"left_joint1.pos": -0.2, "right_joint1.pos": 0.23})
        robot.send_action(dict(reversed(action.items())))
    for port, count, angle in [(3, 6, -0.2), (1, 7, 0.23)]:
        assert any(
            len(row["commands"]) == count and row["commands"][0][0] == angle
            for row in events(tmp_path, port)
            if row["event"] == "write"
        )


def test_dual_invalid_second_target_never_sends_first(tmp_path):
    bot = make_robot_from_config(
        PantheraV2DualFollowerConfig(
            calibration_dir=tmp_path,
            left_param_path=config(tmp_path, 3),
        )
    )
    with bot:
        action = bot.get_observation()
        action.update({"left_joint1.pos": -0.13, "right_joint1.pos": 999.0})
        with pytest.raises(PantheraV2Error, match="outside"):
            bot.send_action(action)
        assert not bot.is_connected
    assert all(r["commands"][0][0] != -0.13 for r in events(tmp_path, 3) if r["event"] == "write")
    for port in [1, 3]:
        assert events(tmp_path, port)[-1]["event"] == "brake"


@pytest.mark.parametrize("failure", ["fault", "nan", "stale", "fail-send-1"])
def test_motor_failure_stops_worker(tmp_path, failure):
    bot = make_robot_from_config(PantheraV2FollowerConfig(calibration_dir=tmp_path))
    with bot:
        (tmp_path / failure).touch()
        deadline = time.monotonic() + 2.0
        with pytest.raises(PantheraV2Error):
            while time.monotonic() < deadline:
                bot.get_observation()
                time.sleep(0.02)
        assert not bot.is_connected
        with pytest.raises(DeviceNotConnectedError):
            bot.send_action(dict.fromkeys(NAMES, 0))
    assert events(tmp_path)[-1]["event"] == "brake"


def test_conflicting_ports_and_partial_connection_cleanup(tmp_path):
    with pytest.raises(ValueError, match="share CAN"):
        make_robot_from_config(
            PantheraV2DualFollowerConfig(
                calibration_dir=tmp_path,
                left_param_path="robot_param/Follower.yaml",
            )
        )
    assert not list(tmp_path.glob("*.log"))
    bot = make_robot_from_config(
        PantheraV2DualFollowerConfig(
            calibration_dir=tmp_path,
            left_param_path=config(tmp_path, 3),
        )
    )
    (tmp_path / "fail-init-1").touch()
    with pytest.raises(PantheraV2Error, match="initialization failure"):
        bot.connect()
    assert not bot.is_connected
    assert [ev["event"] for ev in events(tmp_path, 3)] == ["open", "brake"]


def test_no_cross_import_or_fallback(tmp_path, monkeypatch):
    parent_modules = [sys.modules.get(n) for n in ("Panthera_lib", "hightorque_robot")]
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    (tmp_path / "hightorque_robot.py").write_text("raise AssertionError('wrong driver')")
    bridge = Bridge(str(SDK), None, {"": "robot_param/Follower.yaml"})
    assert bridge.info["driver"] == "6.1.1" and bridge.info["sdk"] == "2.0.0"
    if not os.getenv("PANTHERA_V2_PYTHON"):
        assert bridge.info["numpy"] == np.__version__
    assert [sys.modules.get(n) for n in ("Panthera_lib", "hightorque_robot")] == parent_modules
    scripts = tmp_path / "panthera_python/scripts/Panthera_lib"
    scripts.mkdir(parents=True)
    (scripts / "__init__.py").touch()
    with pytest.raises(PantheraV2Error, match="Missing V2 wheel"):
        Bridge(str(tmp_path), None, {"": str(SDK / "panthera_python/robot_param/Follower.yaml")})
    assert not list(tmp_path.glob("*.log"))


def test_rejects_unaligned_first_command(tmp_path):
    bot = make_robot_from_config(PantheraV2FollowerConfig(calibration_dir=tmp_path))
    with bot:
        action = bot.get_observation()
        action["joint1.pos"] = 2.0
        with pytest.raises(PantheraV2Error, match="align the arm"):
            bot.send_action(action)
    assert events(tmp_path)[-1]["event"] == "brake"
    assert all(row["commands"][0][0] == 0.12 for row in events(tmp_path) if row["event"] == "write")


def test_rejects_unsafe_free_mode_and_config_drift(tmp_path):
    path = Path(config(tmp_path, 3))
    bot = make_robot_from_config(PantheraV2FollowerConfig(calibration_dir=tmp_path, param_path=str(path)))
    cfg = yaml.safe_load(path.read_text())
    cfg["control"]["kp"][0] += 1
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(PantheraV2Error, match="configuration changed"):
        bot.connect()
    cfg["control"]["torque_kp"][0] = 1.0
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(PantheraV2Error, match="zero torque-mode position gains"):
        Bridge(str(SDK), None, {"": str(path)})
    assert not list(tmp_path.glob("*.log"))
