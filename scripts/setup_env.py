#!/usr/bin/env python3
"""Dell network-recovery installer; all dependencies remain managed by uv.

Run from the SDK Python 3.12 environment after its uv sync.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import urllib.parse
import tomllib
from packaging.tags import sys_tags
from packaging.utils import parse_wheel_filename
from download_locked_wheels import KIT, ROOT, download

LARGE_PACKAGES = [
    "nvidia-cusparse-cu12", "nvidia-cublas-cu12", "isaacsim-robot-motion",
    "llvmlite", "isaacsim-replicator", "isaacsim-asset", "isaacsim-kernel",
    "opencv-python-headless", "warp-lang", "isaacsim-ros2", "nvidia-cudnn-cu12",
    "scipy", "nvidia-nccl-cu12", "isaacsim-extscache-physics", "isaacsim-utils",
    "nvidia-cusolver-cu12", "nvidia-cusparselt-cu12", "nvidia-cufft-cu12",
    "nvidia-nvshmem-cu12", "nvidia-nvjitlink-cu12", "triton",
    "nvidia-curand-cu12", "nvidia-cuda-nvrtc-cu12",
]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mirror", default=None)
    parser.add_argument("--jobs", type=int, default=16)
    args = parser.parse_args()
    if not 1 <= args.jobs <= 64:
        parser.error("jobs must be within 1..64")
    uv = shutil.which("uv") or str(Path.home()/".local/bin/uv")
    os.chdir(ROOT)
    destination = ROOT/"artifacts/wheels"
    destination.mkdir(parents=True, exist_ok=True)
    if not (ROOT/".venv/bin/python").exists():
        subprocess.run([uv, "venv", "--python", "3.12", ".venv"], check=True)
    with (ROOT/"uv.lock").open("rb") as f:
        lock = tomllib.load(f)
    priorities = {tag:i for i, tag in enumerate(sys_tags())}
    specs = []
    for name, filename, size, sha in KIT:
        specs.append((name, f"https://pypi.nvidia.cn/{name}/{filename}", size, sha))
    for name in LARGE_PACKAGES:
        choices = []
        for package in lock["package"]:
            if package["name"] != name: continue
            for wheel in package.get("wheels", []):
                filename = Path(urllib.parse.urlparse(wheel["url"]).path).name
                tags = parse_wheel_filename(filename)[3]
                rank = min((priorities[t] for t in tags if t in priorities), default=None)
                if rank is not None: choices.append((rank, wheel))
        if not choices: raise RuntimeError(f"No locked compatible wheel for {name}")
        wheel = min(choices, key=lambda pair:pair[0])[1]
        specs.append((name, wheel["url"], wheel["size"], wheel["hash"].removeprefix("sha256:")))
    for spec in specs:
        download(spec, destination, args.jobs, args.mirror)
    command = [uv, "sync", "--frozen"]
    for name, *_ in specs: command += ["--no-install-package", name]
    subprocess.run(command, check=True)
    paths = [str(destination/Path(urllib.parse.urlparse(spec[1]).path).name) for spec in specs]
    subprocess.run([uv, "pip", "install", "--python", ".venv/bin/python", "--no-deps", *paths], check=True)
    subprocess.run([uv, "pip", "check", "--python", ".venv/bin/python"], check=True)
    (ROOT/"artifacts/environment-ready").write_text("Locked wheels verified; uv pip check passed\n")
    print("Environment ready. Launcher uses uv run --no-sync to preserve verified local wheel sources.")

if __name__ == "__main__":
    main()
