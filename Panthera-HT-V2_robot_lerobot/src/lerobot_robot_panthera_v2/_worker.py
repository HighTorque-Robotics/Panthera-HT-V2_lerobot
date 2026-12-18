"""Private V2 Python process. No LeRobot imports or hardware access during inspection."""

import json
import math
import platform
import select
import socket
import sys
import sysconfig
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path
from zipfile import ZipFile

PERIOD = 0.01  # SDK 5_teleop_control.py: 100 Hz, independent of LeRobot frame rate
STATE_TIMEOUT = 0.15
IDLE_TIMEOUT = 0.5
MAX_TRACKING_ERROR = 0.35  # radians, arm joints only


def load_driver(scripts):
    """Load the selected SDK's matching wheel without modifying site-packages."""
    tag = f"cp{sys.version_info.major}{sys.version_info.minor}"
    filename = f"hightorque_robot-6.1.1-{tag}-{tag}-linux_{platform.machine()}.whl"
    wheel = Path(scripts).parent / "motor_whl" / filename
    if not wheel.is_file():
        raise FileNotFoundError(
            f"Missing V2 wheel {wheel}; check PANTHERA_V2_SDK_ROOT and PANTHERA_V2_PYTHON"
        )
    # Native extensions cannot be imported from a zip. Linux keeps the loaded .so mapped
    # after unlink; extract only the two runtime files, without touching site-packages.
    with tempfile.TemporaryDirectory(prefix="panthera-driver-") as temp, ZipFile(wheel) as archive:
        archive.extract("hightorque_robot/__init__.py", temp)
        archive.extract("hightorque_robot/_core" + sysconfig.get_config_var("EXT_SUFFIX"), temp)
        sys.path.insert(0, temp)
        try:
            import hightorque_robot as ht

            if not Path(ht.__file__).is_relative_to(temp) or ht.__version__ != "6.1.1":
                raise ImportError(f"Expected V2 driver from {wheel}, got {ht.__file__}")
            return ht
        finally:
            sys.path.remove(temp)


def load_sdk(scripts):
    import numpy as np

    if not np.__version__.startswith(("1.", "2.")):
        raise RuntimeError(f"Unsupported V2 NumPy version {np.__version__}")
    ht = load_driver(scripts)
    sys.path.insert(0, scripts)  # Only this isolated interpreter sees the high-level SDK.
    import Panthera_lib as sdk

    if Path(sdk.__file__).resolve().parent != Path(scripts) / "Panthera_lib" or sdk.__version__ != "2.0.0":
        raise RuntimeError(f"Expected Panthera_lib 2.0.0 from {scripts}; got {sdk.__file__}")
    return sdk, ht


def describe_arm(sdk, ht, path):
    """Use V2's own URDF order and low-level parser, independent of motor display names."""
    import numpy as np
    import yaml

    path = Path(path)
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    robot = config["robot"]
    grip = robot["gripper_installed"]
    if not isinstance(grip, bool):
        raise TypeError(f"{path}: robot.gripper_installed must be a boolean")

    # Bind only the file/model helpers, never Panthera.__init__ or the native Robot base.
    class OfflineModel:
        _create_urdf_without_gripper = sdk.Panthera._create_urdf_without_gripper
        _extract_joint_chain = staticmethod(sdk.Panthera._extract_joint_chain)
        _validate_joint_chain = sdk.Panthera._validate_joint_chain

    model = OfflineModel()
    model.config = config
    model.config_dir = str(path.parent)
    model.gripper_installed = grip
    sdk.Panthera._load_urdf_model(model)
    names = model.joint_names
    if len(names) != 6 or "gripper" in names:
        raise ValueError(f"{path}: expected six Panthera V2 joints, got {names}")
    sdk.Panthera._load_motor_parameters(model)
    sdk.Panthera._load_moveit_parameters(model)
    if np.any(model.torque_kp) or (grip and model.gripper_torque_kp):
        raise ValueError(f"{path}: teaching requires zero torque-mode position gains")
    gravity = sdk.Panthera.get_Gravity(model, np.zeros(6))
    if gravity.shape != (6,) or not np.isfinite(gravity).all():
        raise ValueError(f"{path}: invalid gravity compensation model")
    with tempfile.TemporaryDirectory() as work:
        low_level = sdk.Panthera._prepare_sdk_config(model, str(path), work)
        params = ht.parse_robot_params(low_level)
    ports = {}
    for port in params.can_ports:
        ids = [motor.id for motor in port.motors]
        key = str(port.can_port_id)
        if key in ports or port.can_port_id < 1 or len(ids) != len(set(ids)) or any(i < 1 for i in ids):
            raise ValueError(f"Invalid CAN mapping in {path}: port {key}, motors {ids}")
        ports[key] = ids
    if sum(map(len, ports.values())) != model.total_motor_count:
        raise ValueError(f"{path}: motor count differs from the URDF/gripper configuration")
    limits = robot["joint_limits"]
    lower, upper = list(limits["lower"]), list(limits["upper"])
    if grip:
        names = [*names, "gripper"]
        lower.append(robot["gripper_limits"]["lower"])
        upper.append(robot["gripper_limits"]["upper"])
    for name, lo, hi in zip(names, lower, upper, strict=True):
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise ValueError(f"Invalid {name} limits in {path}")
    torque = robot["max_torque"]
    if len(torque) != 6 or not all(math.isfinite(x) and x > 0 for x in torque):
        raise ValueError(f"Invalid robot.max_torque in {path}")
    return {
        "names": names,
        "ports": ports,
        "lower": lower,
        "upper": upper,
        "max_torque": torque,
        "kp": model.kp.tolist(),
        "kd": model.kd.tolist(),
        "gripper_kp": model.gripper_kp,
        "gripper_kd": model.gripper_kd,
    }


def inspect_arms(sdk, ht, paths):
    import numpy as np
    import pinocchio as pin

    arms = {}
    used = set()
    for side, path in paths.items():
        arm = describe_arm(sdk, ht, path)
        overlap = used.intersection(arm["ports"])
        if overlap:
            raise ValueError(f"Two arms cannot share CAN ports {sorted(overlap)}")
        used.update(arm["ports"])
        arms[side] = arm
    return {
        "sdk": sdk.__version__,
        "driver": ht.__version__,
        "python": platform.python_version(),
        "numpy": np.__version__,
        "pinocchio": pin.__version__,
        "arms": arms,
    }


def reserve_ports(stack, info):
    # Abstract Linux sockets are released by the kernel on exit, including a native SDK exit().
    for arm in info["arms"].values():
        for port in arm["ports"]:
            lock = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
            try:
                lock.bind(f"\0lerobot-panthera-v2-can-{port}")
            except OSError as exc:
                raise RuntimeError(f"CAN port {port} is already in use by another V2 worker") from exc


class Arm:
    def __init__(self, robot, spec):
        self.robot = robot
        self.spec = spec
        self.names = spec["names"]
        self.size = len(self.names)
        actual = list(robot.joint_names) + (["gripper"] if robot.has_gripper else [])
        if actual != self.names or len(robot.Motors) != self.size:
            raise RuntimeError(f"V2 connected joints {actual} differ from configured joints {self.names}")
        self.counters = [None] * self.size
        self.updated = [0.0] * self.size
        self.target = None
        self.command_at = None

    def sample(self, initial=False):
        # request_motor_state() flushes itself in 6.1.1. MotorState.num advances asynchronously.
        self.robot.send_get_motor_state_cmd()
        states = [m.get_motor_state() for m in self.robot.Motors]
        now = time.monotonic()
        for i, (name, state) in enumerate(zip(self.names, states, strict=True)):
            if state is None or not state.fw_version.data32 or state.fault:
                raise RuntimeError(f"{name} offline or fault={getattr(state, 'fault', None)}")
            if self.counters[i] is not None and state.num != self.counters[i]:
                self.updated[i] = now
            self.counters[i] = state.num
            if not initial and now - self.updated[i] > STATE_TIMEOUT:
                raise RuntimeError(f"Stale feedback from {name}")
        if initial and not all(self.updated):
            return False
        self.positions = [s.position for s in states]
        if not all(
            math.isfinite(x) and abs(x) < 998 for s in states for x in (s.position, s.velocity, s.torque)
        ):
            raise RuntimeError("Invalid V2 motor feedback")
        return True

    def validate(self, values):
        for name, value, lo, hi in zip(
            self.names, values, self.spec["lower"], self.spec["upper"], strict=True
        ):
            if not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError(f"{name} target {value} outside [{lo}, {hi}]")

    def prepare(self, free, target=None):
        """Validate both arms before either sends. Use the configured gains and measured initial pose."""
        import numpy as np

        robot = self.robot
        now = time.monotonic()
        if free:
            self.target = [0.0] * self.size
            self.command_at = None
        elif target is not None:
            self.target = target
            self.command_at = now
        elif self.target is None or (self.command_at is not None and now - self.command_at > IDLE_TIMEOUT):
            self.target = self.positions.copy()
            self.command_at = None
        self.validate(self.target)
        if not free:
            # Reject discontinuities (especially on the first teleop/replay frame) rather than
            # driving an unaligned arm directly to a distant pose at the SDK position gains.
            for name, desired, actual in zip(
                self.names[:6], self.target[:6], self.positions[:6], strict=True
            ):
                if abs(desired - actual) > MAX_TRACKING_ERROR:
                    raise ValueError(f"{name} target outside tracking window; align the arm before starting")
        torque = np.asarray(robot.get_Gravity(self.positions[:6]), dtype=float)
        if torque.shape != (6,) or not np.isfinite(torque).all():
            raise RuntimeError("Invalid V2 gravity compensation")
        limits = np.asarray(self.spec["max_torque"])
        self.torque = np.clip(torque, -limits, limits)

    def send(self, free):
        r = self.robot
        if r.has_gripper:
            ok = r.gripper_control_MIT(
                self.target[-1],
                0.0,
                0.0,
                r.gripper_torque_kp if free else r.gripper_kp,
                r.gripper_torque_kd if free else r.gripper_kd,
                send=False,
            )
            if not ok:
                raise RuntimeError("V2 SDK rejected gripper command")
        # V2 sends the whole packet here, including the staged gripper command.
        if not r.pos_vel_tqe_kp_kd(
            self.target[:6],
            [0.0] * 6,
            self.torque,
            r.torque_kp if free else r.kp,
            r.torque_kd if free else r.kd,
        ):
            raise RuntimeError("V2 SDK rejected joint command")


def receive(sock):
    data = sock.recv(65536)
    return json.loads(data) if data else {"op": "close"}


def reply(sock, **message):
    sock.sendall(json.dumps(message, allow_nan=False).encode())


def control(sock, arms, leader):
    deadline = time.monotonic() + 2.0
    while True:
        # Poll both arms each cycle, even if the first is still waiting for feedback.
        fresh = [arm.sample(initial=True) for arm in arms]
        if all(fresh):
            break
        if time.monotonic() >= deadline:
            raise RuntimeError("No fresh feedback from all configured motors during startup")
        time.sleep(PERIOD)
    free = leader
    request = {"op": "connect"}
    next_tick = time.monotonic()
    while True:
        op = request["op"]
        if op == "close":
            return
        if op == "teach" and not leader:
            free = request["enabled"]
            for arm in arms:
                arm.target = None
        elif op == "write":
            if free or len(request["values"]) != sum(a.size for a in arms):
                raise ValueError("Invalid position command for current V2 mode or joint count")
        elif op not in ("connect", "tick", "read"):
            raise ValueError(f"Unknown V2 command: {op}")

        now = time.monotonic()
        if now >= next_tick or op != "read":
            offset = 0
            for arm in arms:
                arm.sample()
                values = request["values"][offset : offset + arm.size] if op == "write" else None
                arm.prepare(free, values)
                offset += arm.size
            for arm in arms:
                arm.send(free)
            next_tick = now + PERIOD
        if op != "tick":
            reply(sock, result=[v for arm in arms for v in arm.positions])
        ready, _, _ = select.select([sock], [], [], max(0, next_tick - time.monotonic()))
        request = receive(sock) if ready else {"op": "tick"}


def run(sock):
    request = receive(sock)
    if request["op"] not in ("inspect", "connect"):
        raise ValueError("V2 worker expects inspect or connect")
    sdk, ht = load_sdk(request["scripts"])
    info = inspect_arms(sdk, ht, request["paths"])
    if request["op"] == "inspect":
        reply(sock, result=info)
        return
    if info != request["expected"]:
        raise RuntimeError("V2 configuration changed after feature discovery; recreate the device")
    with ExitStack() as stack:
        reserve_ports(stack, info)
        arms = []
        for side, path in request["paths"].items():
            robot = sdk.Panthera(path)
            stack.callback(robot.set_brake)
            arms.append(Arm(robot, info["arms"][side]))
        control(sock, arms, request["leader"])
    reply(sock, result=None)


def main():
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        try:
            run(channel)
        except (Exception, SystemExit) as exc:  # noqa: BLE001 - forward SDK failures across IPC
            try:
                reply(channel, error=f"{type(exc).__name__}: {exc}")
            except OSError:
                pass  # The parent disconnected; ExitStack has already attempted braking.
            sys.exit(1)


if __name__ == "__main__":
    main()
