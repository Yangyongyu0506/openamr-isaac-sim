"""Native Isaac Sim 6.0.1 process. Launch with scripts/run_sim.sh."""
from __future__ import annotations
import argparse
import json
import os
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[2]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--webrtc", action="store_true")
    parser.add_argument("--stream-ip", default=None)
    parser.add_argument("--endpoint", default="tcp://127.0.0.1:5555")
    parser.add_argument("--state-endpoint", default="tcp://127.0.0.1:5556")
    parser.add_argument("--frames", type=int, default=0, help="0 runs until the window closes")
    parser.add_argument("--capture", type=Path)
    parser.add_argument("--control-config", type=Path, default=ROOT / "config/control.yaml")
    args, kit_args = parser.parse_known_args()
    import sys
    sys.argv = [sys.argv[0]] + kit_args
    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    import importlib.metadata
    if importlib.metadata.version("isaacsim") != "6.0.1.0":
        raise RuntimeError("This environment must use Isaac Sim 6.0.1.0")
    from isaacsim.simulation_app import SimulationApp
    documents = ROOT / "artifacts/kit-documents"
    for directory in (documents, documents / "shared", documents / "apps"):
        directory.mkdir(parents=True, exist_ok=True)
    extra_args = [f"--/app/tokens/{token}={path}" for token, path in (
        ("omni_documents", documents), ("shared_documents", documents / "shared"),
        ("app_documents", documents / "apps"))]
    (ROOT / "artifacts/ready.json").unlink(missing_ok=True)
    app = SimulationApp({"headless": args.headless, "active_gpu": 0, "multi_gpu": False,
                         "extra_args": extra_args,
                         "width": 1280, "height": 720, "hide_ui": False, "renderer": "RaytracedLighting"})
    rpc = None
    exit_code = 0
    try:
        import numpy as np
        from pxr import UsdLux, UsdPhysics
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import FixedCuboid, DynamicCuboid
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.core.utils.viewports import set_camera_view
        from isaacsim.core.utils.extensions import enable_extension
        from openarm2_tinker_sdk import RobotModel
        from .runtime import RobotRuntime
        from .rpc import RpcServer
        if args.webrtc:
            import carb
            settings = carb.settings.get_settings()
            prefix = "/exts/omni.kit.livestream.app/primaryStream"
            if args.stream_ip:
                settings.set(prefix + "/publicIp", args.stream_ip)
            settings.set(prefix + "/signalPort", 49100)
            settings.set(prefix + "/streamPort", 47998)
            settings.set(prefix + "/streamType", "webrtc")
            settings.set("/app/window/drawMouse", True)
            enable_extension("omni.kit.livestream.app")
        report = json.loads((ROOT / "artifacts/usd/import_report.json").read_text())
        model = RobotModel()
        if report["model_id"] != model.model_id:
            raise RuntimeError("Regenerate USD: model identity differs from the SDK")
        world = World(stage_units_in_meters=1.0, physics_dt=1/240, rendering_dt=1/60)
        world.scene.add_default_ground_plane()
        add_reference_to_stage(report["usd_path"], "/World/OpenAMR")
        stage = world.stage
        roots = [p for p in stage.Traverse()
                 if str(p.GetPath()).startswith("/World/OpenAMR")
                 and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if len(roots) != 1:
            raise RuntimeError(f"Expected one articulation root, got {[str(p.GetPath()) for p in roots]}")
        robot = world.scene.add(SingleArticulation(prim_path=str(roots[0].GetPath()), name="openamr"))
        world.scene.add(FixedCuboid(prim_path="/World/Table", name="table",
            position=np.array([.80, 0, .35]), scale=np.array([.50, 1.0, .70]),
            color=np.array([.32, .37, .42])))
        material = PhysicsMaterial(prim_path="/World/GraspMaterial",
                                  static_friction=1.0, dynamic_friction=.8, restitution=0.0)
        cube = world.scene.add(DynamicCuboid(prim_path="/World/Cube", name="cube",
            position=np.array([.58, .22, .726]), scale=np.array([.04, .04, .04]),
            mass=.03, color=np.array([.9, .25, .07]), physics_material=material))
        light = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        light.CreateIntensityAttr(800)
        set_camera_view(eye=np.array([2.3, 2.1, 1.8]), target=np.array([.2, 0, .85]))
        world.reset()
        robot.initialize()
        runtime = RobotRuntime(robot, cube, world, model, args.control_config)
        runtime.initialize()
        for frame in range(240):
            runtime.advance(1/240)
            world.step(render=False)
            if frame % 4 == 0:
                world.render()
        def capture_image(name):
            from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
            if Path(name).name != name or not name.endswith(".png"):
                raise ValueError("Capture name must be a PNG basename")
            path = ROOT / "artifacts/captures" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            capture_viewport_to_file(get_active_viewport(), str(path))
            return {"requested": True, "path": str(path)}
        runtime.capture_image = capture_image
        rpc = RpcServer(runtime, args.endpoint, args.state_endpoint)
        ready = {"event": "ready", "protocol": 1, "model_id": model.model_id,
                 "joint_names": robot.dof_names, "endpoint": args.endpoint,
                 "state_endpoint": args.state_endpoint, "webrtc": args.webrtc}
        print(json.dumps(ready), flush=True)
        (ROOT / "artifacts/ready.json").write_text(json.dumps(ready, indent=2))
        frame = 0
        deadline = time.monotonic()
        while app.is_running() and (not args.frames or frame < args.frames):
            if world.is_playing():
                rpc.poll()
                runtime.advance(1/240)
                world.step(render=False)
                if frame % 4 == 0:
                    world.render()
                rpc.publish()
                frame += 1
            else:
                app.update()
            deadline += 1/240
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -.25:
                deadline = time.monotonic()
        if args.capture:
            from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
            args.capture.parent.mkdir(parents=True, exist_ok=True)
            capture = capture_viewport_to_file(get_active_viewport(), str(args.capture.resolve()))
            for _ in range(30):
                app.update()
            print(json.dumps({"event": "capture_requested", "path": str(args.capture)}), flush=True)
    except Exception:
        import traceback
        traceback.print_exc()
        exit_code = 1
    finally:
        if rpc is not None:
            rpc.close()
        app.close(exit_code=exit_code)
    if exit_code:
        raise SystemExit(exit_code)

if __name__ == "__main__":
    main()
