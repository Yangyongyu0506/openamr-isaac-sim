#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export OMNI_KIT_ACCEPT_EULA=YES
export UV_NO_PROGRESS=1
UV_BIN="${UV_BIN:-$HOME/.local/bin/uv}"
# Override explicitly if the Dell desktop uses a different display/session.
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
exec "$UV_BIN" run --frozen --no-sync python -m openamr_isaac_sim.server "$@"
