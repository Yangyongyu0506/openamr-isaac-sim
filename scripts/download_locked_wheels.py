#!/usr/bin/env python3
"""Fetch large locked wheels with resumable ranges and mandatory SHA-256 verification.

This is an optional recovery path for slow/truncated downloads on Dell.
Run under the SDK's Python 3.12 environment (packaging is required).
"""
import argparse
import concurrent.futures
import hashlib
import os
from pathlib import Path
import time
import tomllib
import urllib.parse
import urllib.request
from packaging.tags import sys_tags
from packaging.utils import parse_wheel_filename

ROOT = Path(__file__).resolve().parents[1]
KIT = [
    ("isaacsim-extscache-kit-sdk", "isaacsim_extscache_kit_sdk-6.0.1.0-cp312-none-manylinux_2_35_x86_64.whl",
     1686158517, "a39c7a71f7a859e9db4ce6f81382f63a480d7e1938c6f3653702c9e6dd609c5e"),
    ("isaacsim-extscache-kit", "isaacsim_extscache_kit-6.0.1.0-cp312-none-manylinux_2_35_x86_64.whl",
     5879615742, "35b64cf35ce3d31875ef43025f243c8bd03e29cb28fe844b0cd06b76ba535714"),
]

def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()

def download(spec, destination, jobs, mirror):
    name, url, size, sha = spec
    filename = Path(urllib.parse.urlparse(url).path).name
    path = destination / filename
    if path.exists():
        if digest(path) == sha:
            print("VERIFIED (cached)", name, flush=True)
            return
        raise RuntimeError(f"Existing wheel has wrong SHA256: {path}")
    part = path.with_suffix(".partial")
    fd = os.open(part, os.O_CREAT | os.O_RDWR, 0o644)
    os.ftruncate(fd, size)
    chunk = (4 if name.startswith(("isaacsim-", "nvidia-")) else 1)*1024*1024
    def fetch(start):
        end = min(start+chunk, size)-1
        for attempt in range(10):
            try:
                source = url
                if name.startswith(("isaacsim-", "nvidia-")) and attempt < 5:
                    source = "https://pypi.nvidia.cn/" + name + "/" + filename
                elif mirror and url.startswith("https://files.pythonhosted.org/") and attempt < 5:
                    source = url.replace("https://files.pythonhosted.org", mirror.rstrip("/"), 1)
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                request = urllib.request.Request(source, headers={"Range": f"bytes={start}-{end}"})
                begin = time.monotonic()
                with opener.open(request, timeout=8) as response:
                    expected = f"bytes {start}-{end}/{size}"
                    if response.status != 206 or response.headers.get("Content-Range") != expected:
                        raise RuntimeError("Server returned an invalid byte range")
                    offset = start
                    while data := response.read(256*1024):
                        if offset+len(data) > end+1:
                            raise RuntimeError("Excess range data")
                        if os.pwrite(fd, data, offset) != len(data):
                            raise OSError("Short file write")
                        offset += len(data)
                        if time.monotonic()-begin > 40:
                            raise TimeoutError("Slow range: reconnect and retry")
                    if offset != end+1:
                        raise RuntimeError("Truncated range")
                return end-start+1
            except Exception as exc:
                if start == 0 or attempt == 9:
                    print("RETRY", name, start, attempt+1, str(exc), flush=True)
                if attempt == 9:
                    raise
                time.sleep(min(attempt+1, 3))
    try:
        completed = 0
        todo = []
        for start in range(0, size, chunk):
            end = min(start+chunk, size)
            try:
                hole = os.lseek(fd, start, os.SEEK_HOLE)
            except OSError:
                hole = start
            # Resume complete written ranges; always re-fetch the short final range.
            # The final SHA256 remains authoritative even if sparse extent reporting differs.
            if hole >= end and end < size:
                completed += end-start
            else:
                todo.append(start)
        print("FETCH", name, "remaining ranges", len(todo), flush=True)
        reported = -1
        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
            futures = [pool.submit(fetch, start) for start in todo]
            for future in concurrent.futures.as_completed(futures):
                completed += future.result()
                percentage = int(completed/size*100)
                if percentage//10 != reported:
                    print(name, percentage, "%", flush=True)
                    reported = percentage//10
    finally:
        os.close(fd)
    actual = digest(part)
    if actual != sha:
        rejected = part.with_suffix(".sha256-" + actual[:12] + ".invalid")
        part.rename(rejected)
        raise RuntimeError(f"SHA256 mismatch for {name}: {actual}; rejected file saved as {rejected}")
    part.rename(path)
    print("VERIFIED", name, sha, flush=True)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--kit", action="store_true")
    parser.add_argument("--packages", nargs="*", default=[])
    parser.add_argument("--jobs", type=int, default=16)
    parser.add_argument("--mirror", default=None,
                        help="Optional PyPI file mirror; original lockfile hashes are still enforced")
    args = parser.parse_args()
    if not 1 <= args.jobs <= 64:
        parser.error("jobs must be within 1..64")
    specs = []
    if args.kit:
        for name, filename, size, sha in KIT:
            specs.append((name, f"https://pypi.nvidia.cn/{name}/{filename}", size, sha))
    with (ROOT/"uv.lock").open("rb") as f:
        lock = tomllib.load(f)
    priorities = {tag: i for i, tag in enumerate(sys_tags())}
    for name in args.packages:
        candidates = []
        for package in lock["package"]:
            if package["name"] != name:
                continue
            for wheel in package.get("wheels", []):
                filename = Path(urllib.parse.urlparse(wheel["url"]).path).name
                tags = parse_wheel_filename(filename)[3]
                rank = min((priorities[t] for t in tags if t in priorities), default=None)
                if rank is not None:
                    candidates.append((rank, wheel))
        if not candidates:
            raise RuntimeError(f"No compatible locked wheel: {name}")
        wheel = min(candidates, key=lambda x:x[0])[1]
        specs.append((name, wheel["url"], wheel["size"], wheel["hash"].removeprefix("sha256:")))
    destination = ROOT/"artifacts/wheels"
    destination.mkdir(parents=True, exist_ok=True)
    for spec in specs:
        download(spec, destination, args.jobs, args.mirror)

if __name__ == "__main__":
    main()
