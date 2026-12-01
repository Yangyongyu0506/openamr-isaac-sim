#!/usr/bin/env python3
"""Generate the native-simulation URDF and the SDK model from pinned sources.

Run with: uv run --project ../openarm2-tinker-sdk --with xacro==2.1.1 python scripts/build_models.py
No ROS installation or running ROS node is required.
"""
from __future__ import annotations

import copy
import hashlib
import json
import shutil
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
import xacro.substitution_args

ROOT = Path(__file__).resolve().parents[1]
PINS = {
    "openamr-upperbody-sw": "e7537f5b88b60f9971a635537f15682d931df418",
    "openamr-platform-sw": "8e7a45428d06b015cdf488ca8e182c450039afbc",
    "openarm_description": "14ff67b638ff1c738a1b9a6be8aaa5ce5ed2c831",
}


def main():
    sources = ROOT / "third_party"
    for name, expected in PINS.items():
        actual = subprocess.check_output(
            ["git", "-C", str(sources / name), "rev-parse", "HEAD"], text=True
        ).strip()
        if actual != expected:
            raise RuntimeError(f"{name}: expected {expected}, got {actual}")
        if subprocess.check_output(
            ["git", "-C", str(sources / name), "status", "--porcelain"], text=True
        ).strip():
            raise RuntimeError(f"Source checkout has changes: {name}")
    packages = {}
    for repo in PINS:
        for package_xml in (sources / repo).rglob("package.xml"):
            name = ET.parse(package_xml).findtext("name")
            if name:
                packages[name] = package_xml.parent
    xacro.substitution_args._eval_find = lambda name: str(packages[name])
    description = packages["openamrobot_upperbody_description"]
    document = xacro.process_file(
        str(description / "urdf/combined_robot.xacro"),
        mappings={"hardware_profile": "mock", "sim_dynamics": "off",
                  "roadmap_masses": "true"},
    )
    robot = ET.fromstring(document.toxml())
    for parent in robot.iter():
        for child in list(parent):
            if child.tag in {"gazebo", "ros2_control", "transmission"}:
                parent.remove(child)
    active = {"lift_joint"}
    for side in ("left", "right"):
        active.update(f"openarm_{side}_joint{i}" for i in range(1, 8))
        active.update(f"openarm_{side}_finger_joint{i}" for i in (1, 2))
    for joint in robot.findall("joint"):
        if joint.get("type") != "fixed" and joint.get("name") not in active:
            joint.set("type", "fixed")
            for child in list(joint):
                if child.tag in {"axis", "limit", "dynamics", "mimic"}:
                    joint.remove(child)
    # Stable collision labels survive the importer's fixed-body merging and let
    # USD filters preserve each sourced link pair without excluding an entire torso.
    for link in robot.findall("link"):
        for index, collision in enumerate(link.findall("collision")):
            collision.set("name", f"oa2_collision_{link.get('name')}_{index}")
    names = [node.get("name") for node in robot.findall("link")]
    joint_names = [node.get("name") for node in robot.findall("joint")]
    if len(names) != len(set(names)) or len(joint_names) != len(set(joint_names)):
        raise RuntimeError("Duplicate link or joint names")
    if not active.issubset(joint_names):
        raise RuntimeError(f"Missing active joints: {active - set(joint_names)}")
    mesh_sources = {}
    for mesh in robot.iter("mesh"):
        uri = mesh.get("filename")
        if uri.startswith("package://"):
            package, rel = uri[len("package://"):].split("/", 1)
            path = packages[package] / rel
        elif uri.startswith("file://"):
            path = Path(uri[7:])
        else:
            path = Path(uri)
        path = path.resolve()
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh_sources[uri] = path
        mesh.set("filename", str(path))
    # Identity is independent of checkout location and contains every joint,
    # including origins, axes, mimic relationships and limits.
    kinematic_xml = b"".join(ET.tostring(j) for j in robot.findall("joint"))
    identity = hashlib.sha256(json.dumps(PINS, sort_keys=True).encode() + b"\n" + kinematic_xml).hexdigest()
    sim_dir = ROOT / "artifacts/model"
    sim_dir.mkdir(parents=True, exist_ok=True)
    ET.indent(robot)
    ET.ElementTree(robot).write(sim_dir / "openamr.urdf", encoding="utf-8",
                               xml_declaration=True)
    sdk_dir = ROOT.parent / "openarm2-tinker-sdk/src/openarm2_tinker_sdk/assets"
    sdk_dir.mkdir(parents=True, exist_ok=True)
    sdk_robot = copy.deepcopy(robot)
    for link in sdk_robot.findall("link"):
        for visual in list(link.findall("visual")):
            link.remove(visual)
    copied = {}
    for mesh in sdk_robot.iter("mesh"):
        src = Path(mesh.get("filename"))
        digest = hashlib.sha256(src.read_bytes()).hexdigest()
        dest = sdk_dir / "meshes" / (digest[:16] + "_" + src.name)
        dest.parent.mkdir(exist_ok=True)
        shutil.copy2(src, dest)
        mesh.set("filename", str(dest.relative_to(sdk_dir)))
        copied[str(dest.relative_to(sdk_dir))] = {
            "sha256": digest, "source": str(src.relative_to(sources))}
    ET.indent(sdk_robot)
    ET.ElementTree(sdk_robot).write(sdk_dir / "robot.urdf", encoding="utf-8",
                                   xml_declaration=True)
    srdf = packages["openamrobot_upperbody_moveit"] / "config/openamrobot.srdf"
    shutil.copy2(srdf, sdk_dir / "robot.srdf")
    manifests = {
        "model_id": identity, "source_commits": PINS,
        "base_frame": "base_link", "root_frame": "base_footprint",
        "lift_joint": "lift_joint", "lift_limits": [0.0, 0.350],
        "arms": {}, "collision_meshes": copied,
    }
    for side in ("left", "right"):
        prefix = f"openarm_{side}_"
        candidates = [n for n in names if n.startswith(prefix) and "grasp" in n]
        if len(candidates) != 1:
            raise RuntimeError(f"Expected one grasp frame for {side}, found {candidates}")
        manifests["arms"][side] = {
            "joints": [prefix + f"joint{i}" for i in range(1, 8)],
            "gripper_joint": prefix + "finger_joint1",
            "mimic_joint": prefix + "finger_joint2",
            "base_frame": prefix + "base_link", "tcp_frame": candidates[0],
        }
    for dest in (sdk_dir, sim_dir):
        (dest / "manifest.json").write_text(json.dumps(manifests, indent=2) + "\n")
    notices = sdk_dir / "licenses"
    notices.mkdir(exist_ok=True)
    for repo in PINS:
        for name in ("LICENSE", "LICENSE.txt", "LICENSING.md", "NOTICE", "NOTICE.md"):
            src = sources / repo / name
            if src.is_file():
                shutil.copy2(src, notices / (repo + "-" + name))
    (sdk_dir / "PROVENANCE.md").write_text(
        "# Generated model provenance\n\n"
        "Generated by openamr-isaac-sim/scripts/build_models.py from the exact "
        "commits in manifest.json. Joint origins, axes, arm/lift limits and "
        "inertias come from those sources. Mobile-base joints are fixed for "
        "the agreed stationary-base scope. ROS/Gazebo tags and visuals are "
        "omitted from this SDK collision/kinematic bundle. Collision meshes "
        "are copied without geometry changes; their hashes and source paths "
        "are recorded in manifest.json. The SRDF preserves upstream collision "
        "exclusions and attribution. Original license notices are in licenses/.\n"
    )
    print(json.dumps({"model_id": identity, "links": len(names),
                      "active_joints": len(active), "sdk_collision_meshes": len(copied),
                      "urdf": str(sim_dir / "openamr.urdf")}, indent=2))


if __name__ == "__main__":
    main()
