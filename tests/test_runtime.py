"""Controller tests without Isaac; physical acceptance is a separate live test."""
from pathlib import Path
import numpy as np
import pytest
from openarm2_tinker_sdk import RobotModel
from openamr_isaac_sim.runtime import RobotRuntime

class ArticulationFixture:
    def __init__(self, model):
        self.dof_names = list(model.indices)
        self.q = np.zeros(len(self.dof_names))
    def get_joint_positions(self): return self.q.copy()
    def set_joint_positions(self, q): self.q = q.copy()
    def get_joint_velocities(self): return np.zeros_like(self.q)
    def get_measured_joint_efforts(self): return np.zeros_like(self.q)

class CubeFixture:
    def get_world_pose(self): return np.array([.58,.22,.72]), np.array([1,0,0,0])

@pytest.fixture
def controller():
    model = RobotModel()
    robot = ArticulationFixture(model)
    config = Path(__file__).resolve().parents[1] / "config/control.yaml"
    runtime = RobotRuntime(robot, CubeFixture(), None, model, config)
    # Ideal actuator for controller tests, explicitly NOT a physics substitute.
    def apply():
        for side, indices in runtime.indices.items():
            robot.q[indices] = runtime.command[side]
        robot.q[runtime.lift_index] = runtime.lift_command
    runtime._apply = apply
    runtime.initialize()
    return runtime

def test_start_stop_wait_for_motion_and_hold(controller):
    c = controller
    assert not c.started["left"]
    assert c.handle("start", side="left")
    assert c.transition["left"]["mode"] == "start"
    assert not c.handle("send_position", side="left", positions=c.targets["left"].tolist())
    for _ in range(260): c.advance(1/120)
    assert c.started["left"] and c.transition["left"] is None
    assert c.handle("stop", side="left")
    for _ in range(260): c.advance(1/120)
    assert not c.started["left"] and c.transition["left"] is None
    parked = c.state()["arms"]["left"]["qpos"]
    for _ in range(10): c.advance(1/120)
    np.testing.assert_allclose(c.state()["arms"]["left"]["qpos"], parked)

def test_lift_target_speed_and_reject_bad_commands(controller):
    c = controller
    assert c.handle("lift_move", height=.35)
    previous = c.lift_command
    for _ in range(120):
        c.advance(1/120)
        assert c.lift_command-previous <= .018/120 + 1e-12
        previous = c.lift_command
    assert c.lift_command == pytest.approx(.018)
    with pytest.raises(ValueError): c.handle("lift_move", height=.351)
    with pytest.raises(ValueError): c.handle("lift_move", height=float("nan"))
    c.handle("lift_stop")
    c.advance(1/120)
    assert c.lift_command == pytest.approx(.018)

def test_direct_rpc_cannot_bypass_joint_checks(controller):
    c = controller
    c.started["left"] = True
    target = c.targets["left"].copy(); target[3] = 3
    assert c.handle("send_position", side="left", positions=target.tolist()) is False
    assert "joint limit" in c.rejection["left"]
    with pytest.raises(ValueError):
        c.handle("send_position", side="left", positions=[0]*7)
