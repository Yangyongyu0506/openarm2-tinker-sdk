"""Bimanual public facade with identical position units on both backends."""
from __future__ import annotations
import os
import time
import numpy as np
from .kinematics import RobotModel, vector
from .transport import IsaacBackend, RealBackend


class Arm:
    def __init__(self, robot, side):
        self.robot, self.side = robot, side
        self.last_rejection = None
        self._transitioning = False

    @property
    def safety_stop_reason(self):
        state = self.fetch_state()
        return state.get("safety_stop_reason") or self.last_rejection

    def fetch_state(self, refresh=True):
        return self.robot.state()["arms"][self.side]

    def fetch_position(self, refresh=True):
        return np.asarray(self.fetch_state(refresh)["qpos"], dtype=float)

    def fetch_velocity(self, refresh=True):
        return np.asarray(self.fetch_state(refresh)["qvel"], dtype=float)

    def fetch_torque(self, refresh=True):
        return np.asarray(self.fetch_state(refresh)["qtorque"], dtype=float)

    def start(self):
        self.last_rejection = None
        self._transitioning = True
        try:
            return self.robot._backend.start(self.side)
        finally:
            self._transitioning = False

    def stop(self):
        self.last_rejection = None
        self._transitioning = True
        try:
            return self.robot._backend.stop(self.side) is not False and not self.safety_stop_reason
        finally:
            self._transitioning = False

    def _check_target(self, position, snapshot):
        opposite = "right" if self.side == "left" else "left"
        current = snapshot["arms"][self.side]
        if not current["started"] and not self._transitioning:
            return False, "arm is not started"
        return self.robot.model.check_motion(
            self.side, current["qpos"], position, snapshot["arms"][opposite]["qpos"],
            lift=self.robot._lift_height(snapshot)
        )

    def send_position(self, position):
        position = vector(position, 8, "position")
        snapshot = self.robot.state()
        ok, reason = self._check_target(position, snapshot)
        if not ok:
            self.last_rejection = reason
            return False
        result = self.robot._backend.send_position(self.side, position)
        self.last_rejection = None if result else "backend rejected position"
        return result

    def smooth_move(self, position, hz=50.0, duration=2.0):
        position = vector(position, 8, "position")
        if not np.isfinite(hz) or not np.isfinite(duration) or hz <= 0 or duration <= 0:
            raise ValueError("hz and duration must be finite and positive")
        snapshot = self.robot.state()
        ok, reason = self._check_target(position, snapshot)
        if not ok:
            self.last_rejection = reason
            return False
        start = self.robot.model.measured_arm(self.side, snapshot["arms"][self.side]["qpos"])
        steps = max(1, int(np.ceil(hz * duration)))
        deadline = time.monotonic()
        for i in range(1, steps + 1):
            fraction = i / steps
            target = start + fraction * (position - start)
            if self.send_position(target) is False:
                return False
            deadline += duration / steps
            time.sleep(max(0.0, deadline - time.monotonic()))
        return True  # Dispatch completed; use wait_until_reached to verify arrival.

    def wait_until_reached(self, position, tolerance=0.01, timeout=10.0):
        position = vector(position, 8, "position")
        if tolerance <= 0 or timeout <= 0:
            raise ValueError("tolerance and timeout must be positive")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if np.max(np.abs(self.fetch_position() - position)) <= tolerance:
                return True
            time.sleep(0.02)
        return False

    def set_gripper(self, angle, *, duration=1.0, hz=50.0):
        target = self.robot.model.measured_arm(self.side, self.fetch_position())
        target[-1] = float(angle)
        return self.smooth_move(target, hz=hz, duration=duration)

    def open_gripper(self, **kwargs):
        lower, upper = self.robot.model.limits(self.side)[-1]
        return self.set_gripper(lower if abs(lower) > abs(upper) else upper, **kwargs)

    def close_gripper(self, **kwargs):
        return self.set_gripper(0.0, **kwargs)

    def fk(self, positions=None, *, reference="arm", lift_height=None):
        if positions is None:
            positions = self.fetch_position()[:7]
        return self.robot.model.fk(self.side, positions, reference=reference,
            lift_height=None if lift_height is None else self.robot.model.measured_lift(lift_height))

    def ik(self, pose, seed=None, *, reference="arm", lift_height=None, **kwargs):
        snapshot = self.robot.state()
        current = self.robot.model.measured_arm(self.side, snapshot["arms"][self.side]["qpos"])
        opposite = "right" if self.side == "left" else "left"
        if reference == "base" and lift_height is None:
            raise ValueError("reference='base' requires explicit lift_height")
        # Arm-relative poses still require the actual lift for whole-robot collision checks.
        actual_lift = self.robot._lift_height(snapshot) if lift_height is None else self.robot.model.measured_lift(lift_height)
        return self.robot.model.ik(
            self.side, pose, current[:7] if seed is None else seed, reference=reference,
            lift_height=actual_lift, other_positions=self.robot.model.measured_arm(opposite, snapshot["arms"][opposite]["qpos"]),
            gripper=current[-1], **kwargs
        )


class Lift:
    def __init__(self, robot):
        self.robot = robot

    def _require_sim(self):
        if self.robot.backend != "isaac":
            raise NotImplementedError("Real lift firmware is outside this SDK's confirmed scope")

    def fetch_state(self):
        self._require_sim()
        return self.robot.state()["lift"]

    def fetch_position(self):
        return float(self.fetch_state()["position"])

    def fetch_velocity(self):
        return float(self.fetch_state()["velocity"])

    def fetch_effort(self):
        return float(self.fetch_state()["effort"])

    def move_to(self, height):
        self._require_sim()
        height = float(height)
        if not np.isfinite(height) or not 0.0 <= height <= 0.350:
            raise ValueError("height must be within [0, 0.350] metres")
        snapshot = self.robot.state()
        current = self.robot.model.measured_lift(snapshot["lift"]["position"])
        for h in np.linspace(current, height, max(2, int(abs(height-current)/0.005)+2)):
            ok, reason = self.robot.model.check_configuration(
                self.robot.model.measured_arm("left", snapshot["arms"]["left"]["qpos"]),
                self.robot.model.measured_arm("right", snapshot["arms"]["right"]["qpos"]), h
            )
            if not ok:
                raise ValueError(reason)
        return self.robot._backend.call("lift_move", height=height)

    def stop(self):
        self._require_sim()
        return self.robot._backend.call("lift_stop")

    def wait_until_reached(self, height, tolerance=0.002, timeout=30.0):
        self._require_sim()
        if tolerance <= 0 or timeout <= 0:
            raise ValueError("tolerance and timeout must be positive")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if abs(self.fetch_position() - height) <= tolerance:
                return True
            time.sleep(0.05)
        return False


class Openarm2:
    def __init__(self, backend="isaac", *, config=None, model_directory=None,
                 endpoint="tcp://127.0.0.1:5555", state_endpoint="tcp://127.0.0.1:5556",
                 timeout=5.0, lift_height=None):
        if backend not in ("isaac", "real"):
            raise ValueError("backend must be 'isaac' or 'real'")
        self.model = RobotModel(model_directory)
        self.backend = backend
        self._real_lift_height = lift_height
        if backend == "isaac":
            self._backend = IsaacBackend(endpoint, state_endpoint, timeout)
            if self._backend.info.get("model_id") != self.model.model_id:
                self._backend.close()
                raise ValueError("SDK and simulator model IDs differ; rebuild the shared models")
        else:
            if lift_height is None and "OPENARM2_LIFT_HEIGHT" in os.environ:
                self._real_lift_height = float(os.environ["OPENARM2_LIFT_HEIGHT"])
            if self._real_lift_height is None:
                raise ValueError("Real OpenAMR collision checking requires lift_height or OPENARM2_LIFT_HEIGHT")
            if not np.isfinite(self._real_lift_height) or not 0 <= self._real_lift_height <= .350:
                raise ValueError("Real lift_height must be within [0, .350] metres")
            self._backend = RealBackend(config or os.environ.get("OPENARM2_CONFIG"))
        self.left, self.right = Arm(self, "left"), Arm(self, "right")
        self.lift = Lift(self)
        if backend == "real":
            # Route driver-owned startup/stop trajectories through the same collision checks.
            self._backend.dispatch = {
                side: driver.send_position for side, driver in self._backend.drivers.items()
            }
            for side, driver in self._backend.drivers.items():
                driver.send_position = getattr(self, side).send_position

    def _lift_height(self, snapshot):
        if snapshot["lift"] is not None:
            return self.model.measured_lift(snapshot["lift"]["position"])
        if self._real_lift_height is None:
            raise ValueError(
                "Set lift_height (or OPENARM2_LIFT_HEIGHT) for the real OpenAMR "
                "collision model; no live lift feedback is available."
            )
        return float(self._real_lift_height)

    def state(self):
        return self._backend.state()

    def states(self, timeout=2.0):
        if self.backend != "isaac":
            raise NotImplementedError("Published-state subscription is an Isaac backend capability")
        return self._backend.states(timeout)

    def start(self):
        if self.left.start() is False:
            return False
        if self.right.start() is False:
            self.left.stop()
            return False
        return True

    def stop(self):
        try:
            left_ok = self.left.stop()
        finally:
            right_ok = self.right.stop()
        return left_ok and right_ok

    def close(self):
        self._backend.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
