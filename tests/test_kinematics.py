import numpy as np
import pytest
from openarm2_tinker_sdk import RobotModel

@pytest.fixture(scope="module")
def model():
    return RobotModel()

@pytest.mark.parametrize("side", ["left", "right"])
def test_fk_ik_roundtrip_with_perturbed_seed(model, side):
    q = np.array([-.3, -.3, .2, 1.2, .2, .1, -.1])
    if side == "right":
        q[:2] *= -1
    target = model.fk(side, q)
    result = model.ik(side, target, q + .05, other_positions=np.zeros(8))
    assert result.success, result.reason
    actual = model.fk(side, result.positions)
    assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) < 1e-4
    assert np.linalg.norm(actual[:3, :3] - target[:3, :3]) < 2e-3
    bounds = model.limits(side)[:7]
    assert np.all(result.positions >= bounds[:, 0])
    assert np.all(result.positions <= bounds[:, 1])

def test_lift_changes_base_pose_only(model):
    q = [0, 0, 0, 1.2, 0, 0, 0]
    a = model.fk("left", q, reference="base", lift_height=0)
    b = model.fk("left", q, reference="base", lift_height=.35)
    np.testing.assert_allclose(b[:3,3] - a[:3,3], [0,0,.35], atol=1e-10)
    np.testing.assert_allclose(model.fk("left", q, lift_height=0),
                               model.fk("left", q, lift_height=.35), atol=1e-10)
    with pytest.raises(ValueError, match="explicit lift"):
        model.fk("left", q, reference="base")

def test_unreachable_ik_reports_failure(model):
    pose = np.eye(4); pose[0,3] = 10
    result = model.ik("left", pose, np.zeros(7), other_positions=np.zeros(8))
    assert not result
    assert result.reason
    assert result.position_error > 9

def test_real_geometry_collision_and_path_rejection(model):
    q = [.12199947, -2.63314836, -1.37627139, 1.46217111,
         1.24331255, -.74307729, .95861523, .14935953]
    assert model.check_configuration(np.zeros(8), np.zeros(8))[0]
    pairs = model.collisions(q, np.zeros(8))
    assert ("head_camera_link", "openarm_left_ee_base_link") in pairs
    ok, reason = model.check_motion("left", np.zeros(8), q, np.zeros(8))
    assert not ok and "self collision" in reason

def test_limits_mimics_and_bad_input(model):
    left = np.zeros(8); left[-1] = .4
    q = model.configuration(left, np.zeros(8), .2)
    spec = model.manifest["arms"]["left"]
    assert q[model.indices[spec["mimic_joint"]][0]] == pytest.approx(.4)
    left[3] = 3
    assert not model.check_configuration(left, np.zeros(8))[0]
    with pytest.raises(ValueError):
        model.configuration(lift=.351)
    with pytest.raises(ValueError):
        model.fk("left", [float("nan")]*7)


def test_feedback_tolerance_does_not_relax_commands(model):
    assert model.measured_lift(-6.3e-7) == 0
    with pytest.raises(ValueError): model.measured_lift(-.001)
    with pytest.raises(ValueError): model.configuration(lift=-6.3e-7)
    q = np.array([0,0,0,1.57,0,0,0,-1e-6])
    target = q.copy(); target[-1] = .4
    assert model.check_motion("left", q, target, np.zeros(8))[0]
    assert not model.check_motion("left", target, q, np.zeros(8))[0]
    q[-1] = -.002
    with pytest.raises(ValueError): model.measured_arm("left", q)
