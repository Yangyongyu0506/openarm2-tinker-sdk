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
