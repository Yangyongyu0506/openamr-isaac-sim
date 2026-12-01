#!/usr/bin/env python3
"""Capture the actual Dell X11 Isaac Sim window, without recording other windows."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import time

def window_geometry(window):
    output = subprocess.check_output(["xwininfo", "-id", window], text=True)
    def field(name):
        match = re.search(re.escape(name)+r":\s*(-?\d+)", output)
        if not match: raise RuntimeError("Missing X11 geometry field: "+name)
        return int(match.group(1))
    return field("Absolute upper-left X"), field("Absolute upper-left Y"), field("Width"), field("Height")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--window", help="X11 window ID; otherwise locate the largest Isaac Sim window")
    parser.add_argument("--png", type=Path)
    parser.add_argument("--video", type=Path)
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--fps", type=float, default=5)
    args = parser.parse_args()
    if not args.png and not args.video: parser.error("--png or --video is required")
    if args.seconds <= 0 or args.fps <= 0: parser.error("seconds and fps must be positive")
    if args.window is None:
        tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
        candidates = []
        for line in tree.splitlines():
            if "Isaac" not in line: continue
            match = re.search(r"(0x[0-9a-f]+).*? (\d+)x(\d+)[+-]", line)
            if match:
                width, height = int(match[2]), int(match[3])
                if width >= 800 and height >= 400:
                    candidates.append((width*height, match[1]))
        if not candidates: raise RuntimeError("No visible Isaac Sim window found")
        args.window = max(candidates)[1]
    x, y, width, height = window_geometry(args.window)
    width -= width%2
    height -= height%2
    from PIL import ImageGrab
    def capture():
        return ImageGrab.grab(bbox=(x,y,x+width,y+height), xdisplay=os.environ.get("DISPLAY", ":0"))
    if args.png:
        args.png.parent.mkdir(parents=True, exist_ok=True)
        capture().save(args.png)
    if args.video:
        import cv2
        import numpy as np
        args.video.parent.mkdir(parents=True, exist_ok=True)
        writer = cv2.VideoWriter(str(args.video), cv2.VideoWriter_fourcc(*"mp4v"),
                                 args.fps, (width,height))
        if not writer.isOpened(): raise RuntimeError("Video encoder could not be opened")
        started = time.monotonic()
        timestamps = []
        try:
            while time.monotonic()-started < args.seconds:
                timestamps.append(time.monotonic()-started)
                writer.write(cv2.cvtColor(np.asarray(capture()), cv2.COLOR_RGB2BGR))
                time.sleep(max(0, started+len(timestamps)/args.fps-time.monotonic()))
        finally:
            writer.release()
        args.video.with_suffix(".json").write_text(json.dumps({
            "source": "actual Dell X11 Isaac Sim window", "window": args.window,
            "resolution": [width,height], "encoded_fps": args.fps,
            "elapsed_seconds": time.monotonic()-started,
            "frame_times_seconds": timestamps}, indent=2)+"\n")
    print(json.dumps({"window": args.window, "bounds": [x,y,width,height],
                      "png": str(args.png) if args.png else None,
                      "video": str(args.video) if args.video else None}))

if __name__ == "__main__":
    main()
