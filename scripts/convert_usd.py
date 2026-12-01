#!/usr/bin/env python3
"""Convert the generated OpenAMR URDF using the Isaac Sim 6.0.1 importer."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim.simulation_app import SimulationApp

app = SimulationApp({"headless": True, "active_gpu": 0, "multi_gpu": False})
try:
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from pxr import Usd, UsdPhysics, PhysxSchema

    root = Path(__file__).resolve().parents[1]
    urdf = root / "artifacts/model/openamr.urdf"
    manifest = json.loads((urdf.parent / "manifest.json").read_text())
    destination = root / "artifacts/usd"
    destination.mkdir(parents=True, exist_ok=True)
    joints = ET.parse(urdf).findall("joint")
    stiffness, damping = {}, {}
    for joint in joints:
        name = joint.get("name")
        if joint.get("type") == "fixed":
            continue
        if name == "lift_joint":
            kp, kd = 200000.0, 15000.0
        elif joint.find("mimic") is not None:
            kp, kd = 0.0, 0.0
        elif "finger" in name:
            kp, kd = 20.0, 1.0
        else:
            index = int(name[-1])
            kp = 600.0 if index <= 2 else 400.0 if index <= 4 else 100.0
            kd = 40.0 if index <= 4 else 8.0
        stiffness[name], damping[name] = kp, kd
    config = URDFImporterConfig(
        urdf_path=str(urdf), usd_path=str(destination),
        fix_base=True, merge_fixed_joints=True, merge_mesh=False,
        allow_self_collision=True, collision_from_visuals=False,
        collision_type="Convex Hull", joint_drive_type="force",
        joint_target_type="position", override_joint_stiffness=stiffness,
        override_joint_damping=damping,
    )
    usd_path = URDFImporter(config).import_urdf()
    stage = Usd.Stage.Open(usd_path)
    by_name = {}
    for prim in stage.Traverse():
        by_name.setdefault(prim.GetName(), []).append(prim)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            api = PhysxSchema.PhysxArticulationAPI.Apply(prim)
            api.CreateSolverPositionIterationCountAttr(16)
            api.CreateSolverVelocityIterationCountAttr(4)
            api.CreateEnabledSelfCollisionsAttr(True)
    limits_written = {}
    for joint in joints:
        limit = joint.find("limit")
        if limit is None:
            continue
        name = joint.get("name")
        matching = [p for p in by_name.get(name, []) if p.IsA(UsdPhysics.Joint)]
        if len(matching) != 1:
            raise RuntimeError(f"Expected one USD joint for {name}, got {len(matching)}")
        prim = matching[0]
        kind = "linear" if joint.get("type") == "prismatic" else "angular"
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        drive.CreateMaxForceAttr(float(limit.get("effort")))
        if joint.find("mimic") is None:
            velocity = float(limit.get("velocity"))
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateMaxJointVelocityAttr(
                velocity if kind == "linear" else math.degrees(velocity)
            )
        limits_written[name] = {"effort": float(limit.get("effort")),
                                "velocity": float(limit.get("velocity"))}
    # Preserve sourced SRDF exclusions; never disable all robot collisions.
    srdf = root.parent / "openarm2-tinker-sdk/src/openarm2_tinker_sdk/assets/robot.srdf"
    applied, absent = 0, []
    for pair in ET.parse(srdf).findall("disable_collisions"):
        first = by_name.get(pair.get("link1"), [])
        second = by_name.get(pair.get("link2"), [])
        if not first or not second:
            absent.append([pair.get("link1"), pair.get("link2")])
            continue
        for a in first:
            for b in second:
                UsdPhysics.FilteredPairsAPI.Apply(a).CreateFilteredPairsRel().AddTarget(b.GetPath())
        applied += 1
    stage.GetRootLayer().Save()
    report = {"usd_path": str(Path(usd_path).resolve()), "model_id": manifest["model_id"],
              "limits": limits_written, "srdf_pairs_applied": applied,
              "srdf_pairs_without_named_prims_after_merging": absent,
              "stiffness": stiffness, "damping": damping}
    (root / "artifacts/usd/import_report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2))
finally:
    app.close()
