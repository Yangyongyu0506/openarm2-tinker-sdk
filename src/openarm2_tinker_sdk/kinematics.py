"""Shared URDF kinematics and self-collision checking, independent of Isaac Sim."""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin


@dataclass(frozen=True)
class IKResult:
    success: bool
    positions: np.ndarray
    position_error: float
    orientation_error: float
    iterations: int
    reason: str

    def __bool__(self):
        return self.success


def vector(value, size: int, name: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must be a finite vector of length {size}")
    return result.copy()


class RobotModel:
    """Full fixed-base OpenAMR model; FK/IK defaults to each arm's base.

    A model instance owns mutable Pinocchio data and is not thread safe.
    Construct independent instances for independent worker threads.
    """

    def __init__(self, directory: str | Path | None = None):
        self.directory = Path(directory) if directory else Path(__file__).parent / "assets"
        manifest = self.directory / "manifest.json"
        if not manifest.is_file():
            raise FileNotFoundError(
                "Robot assets are missing. Run openamr-isaac-sim/scripts/build_models.py."
            )
        self.manifest = json.loads(manifest.read_text())
        self.model_id = self.manifest["model_id"]
        xml = ET.parse(self.directory / "robot.urdf")
        for mesh in xml.iter("mesh"):
            mesh.set("filename", str((self.directory / mesh.get("filename")).resolve()))
        self.xml = ET.tostring(xml.getroot(), encoding="unicode")
        self.model = pin.buildModelFromXML(self.xml)
        self.data = self.model.createData()
        self.geometry = pin.buildGeomFromUrdfString(
            self.model, self.xml, pin.GeometryType.COLLISION
        )
        self.geometry.addAllCollisionPairs()
        pin.removeCollisionPairs(self.model, self.geometry, str(self.directory / "robot.srdf"))
        self.geometry_data = self.geometry.createData()
        self.indices = {}
        for name in self.model.names[1:]:
            joint = self.model.joints[self.model.getJointId(name)]
            if joint.nq != 1 or joint.nv != 1:
                raise ValueError(f"Expected scalar joint {name}; got nq={joint.nq}")
            self.indices[name] = (joint.idx_q, joint.idx_v)
        self.mimics = [
            (j.get("name"), j.find("mimic").attrib)
            for j in xml.findall("joint") if j.find("mimic") is not None
        ]

    def _arm(self, side):
        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        return self.manifest["arms"][side]

    def limits(self, side):
        spec = self._arm(side)
        indices = [self.indices[n][0] for n in spec["joints"] + [spec["gripper_joint"]]]
        return np.column_stack((self.model.lowerPositionLimit[indices],
                                self.model.upperPositionLimit[indices]))

    def measured_arm(self, side, values):
        """Project only tiny feedback overshoot; commands retain strict limits."""
        values = vector(values, 8, side)
        bounds = self.limits(side)
        if np.any(values < bounds[:, 0]-1e-3) or np.any(values > bounds[:, 1]+1e-3):
            raise ValueError(f"{side} measured joint exceeds feedback tolerance (0.001 rad)")
        return np.clip(values, bounds[:, 0], bounds[:, 1])

    @staticmethod
    def measured_lift(height):
        if not np.isfinite(height) or not -1e-5 <= height <= .35001:
            raise ValueError("measured lift exceeds feedback tolerance (0.00001 m)")
        return float(np.clip(height, 0, .350))

    def configuration(self, left=None, right=None, lift=0.0):
        if not np.isfinite(lift) or not 0.0 <= lift <= 0.350:
            raise ValueError("lift must be within [0, 0.350] metres")
        q = pin.neutral(self.model)
        for side, values in (("left", left), ("right", right)):
            if values is None:
                continue
            values = vector(values, 8, side)
            spec = self._arm(side)
            for name, value in zip(spec["joints"] + [spec["gripper_joint"]], values):
                q[self.indices[name][0]] = value
        q[self.indices[self.manifest["lift_joint"]][0]] = lift
        for name, mimic in self.mimics:
            q[self.indices[name][0]] = (
                float(mimic.get("multiplier", 1)) * q[self.indices[mimic["joint"]][0]]
                + float(mimic.get("offset", 0))
            )
        return q

    def _reference(self, side, reference, lift_height):
        if reference == "arm":
            return self._arm(side)["base_frame"], 0.0 if lift_height is None else lift_height
        if reference == "base":
            if lift_height is None:
                raise ValueError("reference='base' requires an explicit lift_height in metres")
            return self.manifest["base_frame"], lift_height
        raise ValueError("reference must be 'arm' or 'base'")

    def fk(self, side, positions, *, reference="arm", lift_height=None):
        positions = vector(positions, 7, "positions")
        frame, lift = self._reference(side, reference, lift_height)
        q = self.configuration(**{side: np.r_[positions, 0.0]}, lift=lift)
        pin.framesForwardKinematics(self.model, self.data, q)
        base = self.data.oMf[self.model.getFrameId(frame)]
        tip = self.data.oMf[self.model.getFrameId(self._arm(side)["tcp_frame"])]
        return (base.inverse() * tip).homogeneous.copy()

    def collisions(self, left, right, lift=0.0):
        q = self.configuration(left, right, lift)
        pin.computeCollisions(self.model, self.data, self.geometry, self.geometry_data, q, False)
        pairs = []
        for pair, result in zip(self.geometry.collisionPairs, self.geometry_data.collisionResults):
            if result.isCollision():
                a, b = (self.geometry.geometryObjects[i] for i in (pair.first, pair.second))
                pairs.append((self.model.frames[a.parentFrame].name,
                              self.model.frames[b.parentFrame].name))
        return pairs

    def check_configuration(self, left, right, lift=0.0):
        for side, values in (("left", left), ("right", right)):
            values = vector(values, 8, side)
            bounds = self.limits(side)
            if np.any(values < bounds[:, 0] - 1e-8) or np.any(values > bounds[:, 1] + 1e-8):
                return False, f"{side} joint limit"
        collisions = self.collisions(left, right, lift)
        return (False, f"self collision: {collisions[:3]}") if collisions else (True, "")

    def check_motion(self, side, start, target, other, *, lift=0.0, max_joint_step=0.025):
        """Check sampled interpolation, not continuous collision certification."""
        target = vector(target, 8, "target")
        try:
            start = self.measured_arm(side, start)
            other = self.measured_arm("right" if side == "left" else "left", other)
        except ValueError as exc:
            return False, str(exc)
        if max_joint_step <= 0:
            raise ValueError("max_joint_step must be positive")
        count = max(1, int(np.ceil(np.max(np.abs(target - start)) / max_joint_step)))
        for t in np.linspace(0, 1, count + 1):
            current = start + t * (target - start)
            args = {"left": other, "right": other, side: current}
            ok, reason = self.check_configuration(**args, lift=lift)
            if not ok:
                return False, f"path sample {t:.4f}: {reason}"
        return True, ""

    def ik(self, side, pose, seed, *, reference="arm", lift_height=None,
           other_positions=None, gripper=0.0, max_iterations=300,
           position_tolerance=1e-4, orientation_tolerance=1e-3,
           check_collisions=True):
        pose = np.asarray(pose, dtype=float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("pose must be a finite 4x4 homogeneous matrix")
        if not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-8):
            raise ValueError("invalid homogeneous last row")
        if not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(pose[:3, :3]), 1, atol=1e-6):
            raise ValueError("pose rotation must belong to SO(3)")
        if max_iterations < 1 or position_tolerance <= 0 or orientation_tolerance <= 0:
            raise ValueError("iterations and tolerances must be positive")
        seed = vector(seed, 7, "seed")
        if check_collisions and other_positions is None:
            raise ValueError("collision-aware IK requires other_positions (8 joints)")
        other = np.zeros(8) if other_positions is None else vector(other_positions, 8, "other_positions")
        ref, lift = self._reference(side, reference, lift_height)
        spec = self._arm(side)
        qi = np.array([self.indices[n][0] for n in spec["joints"]])
        vi = np.array([self.indices[n][1] for n in spec["joints"]])
        bounds = self.limits(side)[:7]
        x = np.clip(seed, bounds[:, 0], bounds[:, 1])
        opposite = "right" if side == "left" else "left"
        q = self.configuration(**{side: np.r_[x, gripper], opposite: other}, lift=lift)
        pin.framesForwardKinematics(self.model, self.data, q)
        target = self.data.oMf[self.model.getFrameId(ref)] * pin.SE3(pose[:3, :3], pose[:3, 3])
        tip_id = self.model.getFrameId(spec["tcp_frame"])
        reason = "iteration limit reached"
        for iteration in range(max_iterations):
            q[qi] = x
            pin.framesForwardKinematics(self.model, self.data, q)
            current = self.data.oMf[tip_id]
            delta = current.actInv(target)
            error = pin.log6(delta).vector
            position_error = float(np.linalg.norm(target.translation - current.translation))
            orientation_error = float(np.linalg.norm(pin.log3(delta.rotation)))
            if position_error <= position_tolerance and orientation_error <= orientation_tolerance:
                if check_collisions:
                    ok, rejection = self.check_configuration(
                        **{side: np.r_[x, gripper], opposite: other}, lift=lift)
                    if not ok:
                        return IKResult(False, x.copy(), position_error, orientation_error,
                                        iteration + 1, rejection)
                return IKResult(True, x.copy(), position_error, orientation_error, iteration + 1, "")
            jacobian = pin.computeFrameJacobian(self.model, self.data, q, tip_id, pin.LOCAL)
            jacobian = -pin.Jlog6(delta.inverse()) @ jacobian[:, vi]
            damping = 1e-6 + min(1e-2, np.linalg.norm(error) * 1e-3)
            step = -jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping * np.eye(6), error)
            step *= min(1.0, 0.15 / max(np.max(np.abs(step)), 1e-12))
            previous_cost = float(error @ error)
            accepted = False
            for scale in (1.0, 0.5, 0.25, 0.1, 0.02):
                candidate = np.clip(x + scale * step, bounds[:, 0], bounds[:, 1])
                q[qi] = candidate
                pin.framesForwardKinematics(self.model, self.data, q)
                candidate_error = pin.log6(self.data.oMf[tip_id].actInv(target)).vector
                if candidate_error @ candidate_error < previous_cost:
                    x = candidate
                    accepted = True
                    break
            if not accepted:
                reason = "solver stalled at a singularity or joint limit"
                break
        # Errors must describe the returned configuration, including the final iteration.
        q[qi] = x
        pin.framesForwardKinematics(self.model, self.data, q)
        current = self.data.oMf[tip_id]
        return IKResult(False, x.copy(), float(np.linalg.norm(target.translation-current.translation)),
                        float(np.linalg.norm(pin.log3(current.rotation.T @ target.rotation))),
                        iteration + 1, reason)
