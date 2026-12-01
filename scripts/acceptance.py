#!/usr/bin/env python3
"""Run against the live simulator; produces measured evidence or fails loudly."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time
import numpy as np
from openarm2_tinker_sdk import Openarm2

def table_path_collisions(robot, target):
    """Validate this demonstration's known table; this is not an obstacle planner."""
    import coal
    import pinocchio as pin
    model = robot.model
    snapshot = robot.state()
    start = model.measured_arm("left", snapshot["arms"]["left"]["qpos"])
    other = model.measured_arm("right", snapshot["arms"]["right"]["qpos"])
    lift = model.measured_lift(snapshot["lift"]["position"])
    table = coal.Box(.50, 1.0, .70)
    table_pose = coal.Transform3s(np.eye(3), np.array([.80, 0, .35]))
    count = max(1, int(np.ceil(np.max(np.abs(target-start))/.025)))
    hits = set()
    for fraction in np.linspace(0, 1, count+1):
        q = model.configuration(start+fraction*(target-start), other, lift)
        pin.updateGeometryPlacements(model.model, model.data, model.geometry, model.geometry_data, q)
        for geometry, pose in zip(model.geometry.geometryObjects, model.geometry_data.oMg):
            result = coal.CollisionResult()
            coal.collide(geometry.geometry, coal.Transform3s(pose.rotation, pose.translation),
                         table, table_pose, coal.CollisionRequest(), result)
            if result.isCollision():
                hits.add(model.model.frames[geometry.parentFrame].name)
    return sorted(hits)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pick-place", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("artifacts/acceptance.json"))
    args = parser.parse_args()
    evidence = {"passed": False, "checks": [], "hardware_tested": False, "joint_tolerance_rad": .02, "lift_arrival_tolerance_m": .002}
    evidence["started_utc"] = datetime.now(timezone.utc).isoformat()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(evidence, indent=2)+"\n")
    def check(name, condition, **measurements):
        evidence["checks"].append({"name": name, "passed": bool(condition), **measurements})
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(evidence, indent=2)+"\n")
        if not condition:
            raise RuntimeError(f"Acceptance failed: {name}: {measurements}")
    with Openarm2(backend="isaac") as robot:
        evidence["model_id"] = robot.model.model_id
        check("start", robot.start())
        for side in ("left", "right"):
            arm = getattr(robot, side)
            initial = arm.fetch_position()
            target = initial.copy(); target[4] += .12
            sent = arm.smooth_move(target, duration=2)
            reached = arm.wait_until_reached(target, tolerance=.02)
            actual = arm.fetch_position()
            check(side+"_joint_control", sent and reached, target=target.tolist(),
                  actual=actual.tolist(), max_error_rad=float(np.max(np.abs(actual-target))))
            check(side+"_restore", arm.smooth_move(initial, duration=2) and
                  arm.wait_until_reached(initial, tolerance=.02))
        check("lift_command", robot.lift.move_to(.02))
        check("lift_arrival", robot.lift.wait_until_reached(.02), actual_m=robot.lift.fetch_position())
        robot.lift.move_to(0)
        check("lift_restore", robot.lift.wait_until_reached(0))
        robot._backend.call("capture", name="control.png")
        if args.pick_place:
            arm = robot.left
            cube = np.asarray(robot.state()["objects"]["cube"]["position"])
            baseline_z = float(cube[2])
            # Source finger geometry extends ~31 mm below grasp_frame.
            # Grip above the cube centre so fingers clear the tabletop.
            grasp = cube + [0,0,.015]
            gripper_target = .4
            base_offset = .098  # pinned model: base_footprint -> base_link
            def move_tcp(world_position, duration=3):
                pose = np.eye(4)
                pose[:3,3] = world_position
                pose[2,3] -= base_offset
                result = arm.ik(pose, seed=[0,0,0,1.57,0,0,0],
                                reference="base", lift_height=robot.lift.fetch_position())
                check("ik_waypoint", result.success, world_position=list(world_position),
                      position_error=result.position_error, reason=result.reason,
                      joint_target=result.positions.tolist())
                target = arm.fetch_position()
                target[:7] = result.positions
                target[-1] = gripper_target
                table_hits = table_path_collisions(robot, target)
                check("table_path_samples", not table_hits, links=table_hits)
                dispatched = arm.smooth_move(target, duration=duration)
                check("waypoint_dispatch", dispatched, reason=arm.safety_stop_reason)
                # Grip closure may stop at the object, so arrival is checked on the 7 arm joints.
                deadline = time.monotonic()+12
                error = float("inf")
                while time.monotonic()<deadline:
                    error = float(np.max(np.abs(arm.fetch_position()[:7]-target[:7])))
                    if error < .02:
                        break
                    time.sleep(.05)
                check("waypoint_arrival", error<.02, max_arm_error_rad=error, actual=arm.fetch_position()[:7].tolist())
            move_tcp(grasp + [-.14,0,.12])
            check("gripper_open", arm.set_gripper(.45))
            gripper_target = .45
            move_tcp(grasp + [0,0,.10])
            move_tcp(grasp)
            check("gripper_close_command", arm.close_gripper(duration=1.5))
            gripper_target = 0.0
            time.sleep(.5)
            move_tcp(grasp + [0,0,.10])
            held_samples = []
            for _ in range(40):
                held_samples.append(robot.state()["objects"]["cube"]["position"])
                time.sleep(.05)
            held = held_samples[-1]
            check("physical_lift", min(p[2] for p in held_samples) > baseline_z+.05,
                  initial_z_m=baseline_z, lifted_position=held, hold_samples=held_samples)
            robot._backend.call("capture", name="grasp.png")
            place = np.array([.62,.34,baseline_z])
            move_tcp(place + [0,0,.115])
            carried = robot.state()["objects"]["cube"]["position"]
            check("physical_carry", np.linalg.norm(np.asarray(carried[:2])-place[:2])<.05
                  and carried[2]>baseline_z+.05, actual=carried)
            move_tcp(place + [0,0,.015])
            check("gripper_release", arm.set_gripper(.45))
            gripper_target = .45
            move_tcp(place + [0,0,.115])
            time.sleep(1)
            final = np.asarray(robot.state()["objects"]["cube"]["position"])
            check("physical_place", np.linalg.norm(final[:2]-place[:2])<.04
                  and abs(final[2]-baseline_z)<.015,
                  actual=final.tolist(), expected=place.tolist())
            robot._backend.call("capture", name="placed.png")
        check("stop", robot.left.stop() is not False and robot.right.stop() is not False)
        evidence["passed"] = True
        args.output.write_text(json.dumps(evidence, indent=2)+"\n")
        print(json.dumps(evidence, indent=2))

if __name__ == "__main__":
    main()
