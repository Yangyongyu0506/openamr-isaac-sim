#!/usr/bin/env python3
"""Convert the generated OpenAMR URDF using the Isaac Sim 6.0.1 importer."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
from isaacsim.simulation_app import SimulationApp

root = Path(__file__).resolve().parents[1]
documents = root / "artifacts/kit-documents"
for directory in (documents, documents / "shared", documents / "apps"):
    directory.mkdir(parents=True, exist_ok=True)
report_path = root / "artifacts/usd/import_report.json"
report_path.unlink(missing_ok=True)
extra_args = [f"--/app/tokens/{token}={path}" for token, path in (
    ("omni_documents", documents), ("shared_documents", documents / "shared"),
    ("app_documents", documents / "apps"))]
app = SimulationApp({"headless": True, "active_gpu": 0, "multi_gpu": False,
                     "extra_args": extra_args})
exit_code = 0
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
            kp, kd = 5.0, 0.4
        else:
            index = int(name[-1])
            kp = 2000.0 if index <= 2 else 1500.0 if index <= 4 else 1000.0
            kd = 80.0 if index <= 4 else 40.0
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
            api.CreateSolverPositionIterationCountAttr(64)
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
    # Resolve source-link collision shapes after fixed-link merging. Body-level
    # filtering would incorrectly suppress unrelated torso/arm contacts.
    # Record outer geometry paths before de-instancing: a mesh prototype may
    # repeat its container name and reuse a left-arm name under the right arm.
    by_name = {}
    for prim in stage.Traverse():
        by_name.setdefault(prim.GetName(), []).append(prim)
    for _ in range(10):
        instances = [p for p in stage.Traverse() if p.IsInstance()]
        if not instances:
            break
        for prim in instances:
            prim.SetInstanceable(False)
    collision_shapes = {}
    for link in ET.parse(urdf).findall("link"):
        shapes = []
        for collision in link.findall("collision"):
            matches = by_name.get(collision.get("name"), [])
            if len(matches) != 1:
                raise RuntimeError(f"Collision label lost during import: {collision.get('name')}: {len(matches)}")
            shapes.extend(p for p in Usd.PrimRange(matches[0]) if p.HasAPI(UsdPhysics.CollisionAPI))
        collision_shapes[link.get("name")] = shapes
    def body_path(prim):
        while prim and not prim.IsPseudoRoot():
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                return prim.GetPath()
            prim = prim.GetParent()
        raise RuntimeError("Collision shape has no rigid-body ancestor")
    srdf = root.parent / "openarm2-tinker-sdk/src/openarm2_tinker_sdk/assets/robot.srdf"
    applied, same_body, no_geometry = 0, 0, 0
    for pair in ET.parse(srdf).findall("disable_collisions"):
        first = collision_shapes[pair.get("link1")]
        second = collision_shapes[pair.get("link2")]
        if not first or not second:
            no_geometry += 1
            continue
        for a in first:
            for b in second:
                if body_path(a) == body_path(b):
                    same_body += 1
                    continue
                UsdPhysics.FilteredPairsAPI.Apply(a).CreateFilteredPairsRel().AddTarget(b.GetPath())
                applied += 1
    stage.GetRootLayer().Save()
    report = {"usd_path": str(Path(usd_path).resolve()), "model_id": manifest["model_id"],
              "limits": limits_written, "srdf_shape_pairs_applied": applied,
              "srdf_shape_pairs_in_same_merged_body": same_body,
              "srdf_link_pairs_without_collision_geometry": no_geometry,
              "collision_shapes_by_link": {k: len(v) for k, v in collision_shapes.items()},
              "stiffness": stiffness, "damping": damping}
    (root / "artifacts/usd/import_report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2))
except Exception:
    import traceback
    traceback.print_exc()
    exit_code = 1
finally:
    app.close(exit_code=exit_code)
if exit_code:
    raise SystemExit(exit_code)
