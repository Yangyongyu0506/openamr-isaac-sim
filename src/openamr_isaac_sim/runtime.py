"""Physics-thread robot controller. No teleportation after initialization."""
import time
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from openarm2_tinker_sdk.kinematics import vector

class RobotRuntime:
    def __init__(self, robot, cube, world, model, config_path):
        self.robot, self.cube, self.world, self.model = robot, cube, world, model
        with open(config_path) as f:
            self.config = yaml.safe_load(f)
        self.names = list(robot.dof_names)
        self.indices = {}
        self.started = {side: False for side in ("left", "right")}
        self.transition = dict.fromkeys(self.started)
        self.rejection = dict.fromkeys(self.started)
        self.targets = {}
        for side, spec in model.manifest["arms"].items():
            self.indices[side] = np.array([self.names.index(n) for n in spec["joints"]+[spec["gripper_joint"]]])
        self.lift_index = self.names.index(model.manifest["lift_joint"])
        limits = {j.get("name"): float(j.find("limit").get("velocity"))
                  for j in ET.fromstring(model.xml).findall("joint") if j.find("limit") is not None}
        self.velocity = {s: np.array([limits[self.names[i]] for i in indices])
                         for s, indices in self.indices.items()}
        self.lift_target = 0.0
        self.lift_command = 0.0
        self.time = 0.0

    def initialize(self):
        q = self.robot.get_joint_positions()
        for side in self.started:
            target = vector(self.config["stop"]["moves"][-1]["position"][side+"_arm"], 8, "park")
            self.targets[side] = target
            q[self.indices[side]] = target
            mimic = self.model.manifest["arms"][side]["mimic_joint"]
            if mimic in self.names:
                q[self.names.index(mimic)] = target[-1]
        ok, reason = self.model.check_configuration(self.targets["left"], self.targets["right"])
        if not ok:
            raise ValueError(f"Initial park configuration: {reason}")
        q[self.lift_index] = 0
        self.robot.set_joint_positions(q)
        self.command = {s: v.copy() for s, v in self.targets.items()}
        self._apply()

    def _apply(self):
        from isaacsim.core.utils.types import ArticulationAction
        indices = np.concatenate([self.indices["left"], self.indices["right"], [self.lift_index]])
        values = np.r_[self.command["left"], self.command["right"], self.lift_command]
        self.robot.apply_action(ArticulationAction(joint_positions=values, joint_indices=indices))

    def state(self):
        q = np.asarray(self.robot.get_joint_positions())
        v = np.asarray(self.robot.get_joint_velocities())
        # PhysX measured scalar actuator efforts; not six-axis link wrenches.
        effort = np.asarray(self.robot.get_measured_joint_efforts())
        result = {"timestamp": time.time(), "sim_time": self.time, "arms": {},
                  "lift": {"position": float(q[self.lift_index]), "velocity": float(v[self.lift_index]),
                           "effort": float(effort[self.lift_index]), "target": self.lift_target}}
        for side, indices in self.indices.items():
            transition = self.transition[side]
            result["arms"][side] = {"qpos": q[indices].tolist(), "qvel": v[indices].tolist(),
                "qtorque": effort[indices].tolist(), "target": self.targets[side].tolist(),
                "drive_target": self.command[side].tolist(), "started": self.started[side],
                "transition": transition["mode"] if transition else None,
                "safety_stop_reason": self.rejection[side]}
        position, orientation = self.cube.get_world_pose()
        result["objects"] = {"cube": {"position": position.tolist(), "orientation_wxyz": orientation.tolist()}}
        return result

    def _check(self, side, target):
        snapshot = self.state()
        other = "right" if side == "left" else "left"
        try:
            lift = self.model.measured_lift(snapshot["lift"]["position"])
        except ValueError as exc:
            self.rejection[side] = str(exc)
            return False
        # Check against both measured and outstanding opposite-arm targets.
        for other_pose in (snapshot["arms"][other]["qpos"], self.targets[other]):
            ok, reason = self.model.check_motion(side, snapshot["arms"][side]["qpos"],
                target, other_pose, lift=lift)
            if not ok:
                self.rejection[side] = reason
                return False
        return True

    def _transition(self, side, mode):
        if side not in self.started:
            raise ValueError("side must be left or right")
        if self.transition[side]:
            raise ValueError("arm is executing a start/stop trajectory")
        if mode == "start" and self.started[side]:
            return True
        moves = self.config[mode]["moves"]
        current = np.asarray(self.state()["arms"][side]["qpos"])
        other = "right" if side == "left" else "left"
        queue = []
        for move in moves:
            target = vector(move["position"][side+"_arm"], 8, "trajectory position")
            duration = float(move["duration"])
            hz = float(move.get("hz", 50))
            if not np.isfinite(duration) or duration <= 0 or not np.isfinite(hz) or hz <= 0:
                raise ValueError("trajectory duration and hz must be finite and positive")
            for other_pose in (self.state()["arms"][other]["qpos"], self.targets[other]):
                ok, reason = self.model.check_motion(side, current, target, other_pose,
                    lift=self.model.measured_lift(self.state()["lift"]["position"]))
                if not ok:
                    self.rejection[side] = reason
                    return False
            queue.append((current.copy(), target, duration, hz))
            current = target
        if not queue:
            raise ValueError("start/stop moves cannot be empty")
        self.rejection[side] = None
        self.transition[side] = {"mode": mode, "queue": queue, "elapsed": 0.0}
        return True

    def handle(self, method, **args):
        if method == "hello":
            return {"protocol": 1, "model_id": self.model.model_id, "backend": "isaac",
                    "version": "6.0.1.0", "lift": True,
                    "transition_timeout": 2*sum(float(m["duration"]) for key in ("start","stop")
                         for m in self.config[key]["moves"]) + self.config["arrival_timeout"]}
        if method == "state":
            return self.state()
        if method == "capture":
            return self.capture_image(args["name"])
        if method in ("start", "stop"):
            return self._transition(args["side"], method)
        if method == "send_position":
            side = args["side"]
            if side not in self.started:
                raise ValueError("side must be left or right")
            if not self.started[side] or self.transition[side]:
                return False
            target = vector(args["positions"], 8, "positions")
            if not self._check(side, target):
                return False
            self.targets[side] = target
            self.rejection[side] = None
            return True
        if method == "lift_move":
            target = float(args["height"])
            if not np.isfinite(target) or not 0 <= target <= .35:
                raise ValueError("lift height outside [0, .350] m")
            snapshot = self.state()
            for h in np.linspace(np.clip(snapshot["lift"]["position"],0,.35), target, 72):
                ok, reason = self.model.check_configuration(self.targets["left"], self.targets["right"], h)
                if not ok:
                    raise ValueError(reason)
            self.lift_target = target
            return True
        if method == "lift_stop":
            self.lift_target = self.model.measured_lift(self.state()["lift"]["position"])
            return True
        raise ValueError(f"Unknown method: {method}")

    def advance(self, dt):
        self.time += dt
        for side in self.started:
            transition = self.transition[side]
            if transition:
                transition["elapsed"] += dt
                start, target, duration, hz = transition["queue"][0]
                elapsed = transition["elapsed"]
                alpha = 1.0 if elapsed >= duration else int(elapsed*hz)/(hz*duration)
                candidate = start + alpha*(target-start)
                if not self._check(side, candidate):
                    self.transition[side] = None
                    self.started[side] = False
                    self.targets[side] = np.asarray(self.state()["arms"][side]["qpos"])
                else:
                    self.targets[side] = candidate
                    if alpha == 1:
                        error = np.max(np.abs(np.asarray(self.state()["arms"][side]["qpos"]) - target))
                        if error <= self.config["arrival_tolerance"]:
                            transition["queue"].pop(0)
                            transition["elapsed"] = 0
                            if not transition["queue"]:
                                self.started[side] = transition["mode"] == "start"
                                self.transition[side] = None
                        elif transition["elapsed"] > duration + self.config["arrival_timeout"]:
                            self.rejection[side] = "start/stop trajectory arrival timeout"
                            self.transition[side] = None
                            self.started[side] = False
                            self.targets[side] = np.asarray(self.state()["arms"][side]["qpos"])
            self.command[side] += np.clip(self.targets[side]-self.command[side],
                                         -self.velocity[side]*dt, self.velocity[side]*dt)
        self.lift_command += float(np.clip(self.lift_target-self.lift_command, -.018*dt, .018*dt))
        self._apply()
