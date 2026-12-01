"""Offline contract tests; these are not physical-hardware acceptance."""
import numpy as np
import pytest
from openarm2_tinker_sdk.transport import RealBackend


class DriverFixture:
    def __init__(self, side, config):
        self.side, self.config = side, config
        self.started = False
        self.safety_stop_reason = None
        self.positions = np.arange(8) / 10
        self.calls = []

    def fetch_state(self, refresh=True):
        self.calls.append(("read", refresh))
        return dict(qpos=self.positions, qvel=np.zeros(8), qtorque=np.ones(8))

    def start(self):
        self.calls.append(("start",))
        self.started = True
        return True

    def stop(self):
        self.calls.append(("stop",))
        self.started = False

    def send_position(self, positions):
        self.calls.append(("command",))
        if self.safety_stop_reason:
            return False
        self.positions = np.asarray(positions)
        return True


def test_calibrated_driver_positions_are_not_offset_twice_and_no_auto_enable():
    backend = RealBackend({"calibration": "fixture"}, driver_factory=DriverFixture)
    assert all(not d.started for d in backend.drivers.values())
    state = backend.state()
    np.testing.assert_allclose(state["arms"]["left"]["qpos"], np.arange(8)/10)
    assert state["lift"] is None
    assert backend.start("left")
    assert backend.send_position("left", np.zeros(8))
    backend.drivers["left"].safety_stop_reason = "fixture rejection"
    assert backend.send_position("left", np.ones(8)) is False
    backend.close()
    assert not backend.drivers["left"].started


def test_real_configuration_is_required():
    with pytest.raises(ValueError, match="calibrated"):
        RealBackend(None, driver_factory=DriverFixture)


def test_missing_lift_height_rejected_before_driver_creation(monkeypatch):
    import openarm2_tinker_sdk.robot as module
    monkeypatch.delenv("OPENARM2_LIFT_HEIGHT", raising=False)
    calls = []
    monkeypatch.setattr(module, "RealBackend", lambda config: calls.append(config))
    with pytest.raises(ValueError, match="requires lift_height"):
        module.Openarm2(backend="real", config="unused.yaml")
    assert calls == []


def test_facade_routes_driver_transitions_through_shared_checks(monkeypatch):
    import openarm2_tinker_sdk.robot as module
    class TransitionDriver(DriverFixture):
        def __init__(self, side, config):
            super().__init__(side, config)
            self.positions = np.array([0,0,0,1.57,0,0,0,0.])
        def start(self):
            target = self.positions.copy()
            target[-1] = .4 if self.side == "left_arm" else -.4
            ok = self.send_position(target)
            self.started = ok
            return ok
        def stop(self):
            target = self.positions.copy(); target[-1] = 0
            self.send_position(target)
            self.started = False
    backend = RealBackend({}, driver_factory=TransitionDriver)
    monkeypatch.setattr(module, "RealBackend", lambda config: backend)
    with module.Openarm2(backend="real", config="fixture", lift_height=0) as robot:
        assert robot.start()
        assert robot.left.fetch_position()[-1] == .4
        invalid = robot.left.fetch_position(); invalid[3] = 3
        before = len(backend.drivers["left"].calls)
        assert not robot.left.send_position(invalid)
        assert not any(call[0] == "command" for call in backend.drivers["left"].calls[before:])
        assert robot.stop()
        assert not any(d.started for d in backend.drivers.values())


def test_bimanual_stop_reports_either_rejection_and_attempts_both():
    from openarm2_tinker_sdk import Openarm2
    from types import SimpleNamespace
    calls=[]
    robot=Openarm2.__new__(Openarm2)
    robot.left=SimpleNamespace(stop=lambda: calls.append("left") or True)
    robot.right=SimpleNamespace(stop=lambda: calls.append("right") or False)
    assert robot.stop() is False
    assert calls == ["left", "right"]


def test_failed_start_still_disables_motor_attempts():
    class FailedDriver(DriverFixture):
        def start(self):
            self.calls.append(("enabled_but_start_failed",))
            return False
    backend = RealBackend({}, driver_factory=FailedDriver)
    assert backend.start("left") is False
    assert ("stop",) in backend.drivers["left"].calls
    backend.close()


def test_start_exception_is_cleaned_up_even_when_started_false():
    class BrokenDriver(DriverFixture):
        def start(self):
            raise RuntimeError("startup interrupted after enabling")
    backend = RealBackend({}, driver_factory=BrokenDriver)
    with pytest.raises(RuntimeError): backend.start("left")
    backend.close()
    assert ("stop",) in backend.drivers["left"].calls


def test_stop_reports_driver_safety_failure_after_disabling(monkeypatch):
    import openarm2_tinker_sdk.robot as module
    backend = RealBackend({}, driver_factory=DriverFixture)
    monkeypatch.setattr(module, "RealBackend", lambda config: backend)
    robot = module.Openarm2(backend="real", config="fixture", lift_height=0)
    backend.drivers["left"].started = True
    backend.drivers["left"].safety_stop_reason = "interrupted park"
    assert robot.left.stop() is False
    assert not backend.drivers["left"].started
    robot.close()
