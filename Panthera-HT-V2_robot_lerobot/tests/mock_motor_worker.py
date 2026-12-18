"""Run the actual worker and V2 high-level SDK, replacing only the native hardware boundary."""

import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/lerobot_robot_panthera_v2"))
import _worker

load_driver = _worker.load_driver


OUT = Path(os.environ["TEST_PANTHERA_OUTPUT"])


class Motor:
    def __init__(self, number, position):
        self.number = number
        self.command = None
        self.state = SimpleNamespace(
            name=f"display-{number}",
            model="offline",
            position=position,
            velocity=0.0,
            torque=0.0,
            fault=0,
            num=0,
            fw_version=SimpleNamespace(data32=1),
        )

    def get_id(self):
        return self.number

    def get_motor_state(self):
        return self.state

    def pos_vel_tqe_kp_kd(self, *args):
        self.command = list(map(float, args))


class FakeRobot:
    def __init__(self, path):
        params = ht.parse_robot_params(path)
        self.port = params.can_ports[0].can_port_id
        self.log("open")
        if (OUT / f"fail-init-{self.port}").exists():
            raise RuntimeError("simulated initialization failure")
        positions = [0.12, 0.21, 0.3, -0.4, 0.05, 0.06, -0.19 if self.port == 2 else 0.65]
        self.motors = [Motor(m.id, positions[i]) for i, m in enumerate(params.can_ports[0].motors)]
        self.braking = False

    def log(self, event, **fields):
        with (OUT / f"port-{self.port}.log").open("a") as stream:
            print(json.dumps({"event": event, **fields}), file=stream)

    def request_motor_state(self):
        for motor in self.motors:
            if not (OUT / "stale").exists():
                motor.state.num += 1
        if (OUT / "nan").exists():
            self.motors[0].state.position = float("nan")
        if (OUT / "fault").exists():
            self.motors[0].state.fault = 17

    def send(self):
        if self.braking:
            self.log("brake")
            return
        if (OUT / f"fail-send-{self.port}").exists():
            raise RuntimeError("simulated send failure")
        commands = [m.command for m in self.motors]
        assert all(commands), "expected one complete packet including the optional gripper"
        self.log("write", commands=commands)
        for m in self.motors:
            m.command = None

    def brake(self):
        self.braking = True


def mock_driver(scripts):
    global ht
    ht = load_driver(scripts)
    ht.Robot = FakeRobot
    return ht


if __name__ == "__main__":
    _worker.load_driver = mock_driver
    _worker.main()
