#!/usr/bin/env bash
# CloudXR runtime + web client for the AR view (./run.sh xr-runtime). Keep it running; start ./run.sh xr in
# another terminal. Uses Isaac Capture (formerly Isaac Teleop) in a project-local venv, so the Isaac Sim
# Python environment is untouched; the web client comes from the same release at https://<ip>:48322/client/.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CAPTURE_VERSION="${CAPTURE_VERSION:-1.6.152}"
VENV="$PROJECT_DIR/.cache/cloudxr-venv"
CXR_DIR="${CXR_DIR:-$PROJECT_DIR/.cache/cloudxr}"

if ! "$VENV/bin/python" -c "import importlib.metadata as m, sys; sys.exit(m.version('isaaccapture') != '$CAPTURE_VERSION')" 2>/dev/null; then
    echo "Installing isaaccapture[cloudxr]==$CAPTURE_VERSION into $VENV"
    if command -v uv >/dev/null; then
        [[ -x "$VENV/bin/python" ]] || uv venv -q --python 3.11 --seed "$VENV"
        VIRTUAL_ENV="$VENV" uv pip install -q "isaaccapture[cloudxr]==$CAPTURE_VERSION"
    else
        [[ -x "$VENV/bin/python" ]] || python3 -m venv "$VENV"
        "$VENV/bin/python" -m pip install -q "isaaccapture[cloudxr]==$CAPTURE_VERSION"
    fi
fi

"$VENV/bin/python" - <<'PY'
import socket
for port, name in ((49100, "CloudXR signalling / Isaac Sim WebRTC"), (48322, "CloudXR web client")):
    with socket.socket() as sock:
        # only a listening socket counts: connections of a runtime just stopped linger (TIME_WAIT) for a minute
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", port))
        except OSError:
            raise SystemExit(f"Port {port} ({name}) is in use: stop ./run.sh (WebRTC) or another CloudXR runtime first.")
PY

ip="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="src") print $(i+1)}')"
ip="${PUBLIC_IP:-${ip:-<workstation-ip>}}"
cat <<MSG

On the Quest 3 (Meta Quest Browser), open:

    https://$ip:48322/client/?serverIP=$ip&port=48322&codec=av1

  1. First time only: accept the self-signed certificate warning.
  2. Pick "AR Immersive", leave "Headless" OFF, press CONNECT. Keep the codec on AV1.
  3. Start the twin in another terminal: ./run.sh xr (either order works).

MSG

export TELEOP_WEB_CLIENT_STATIC_DIR="$PROJECT_DIR/.cache/cloudxr-client/$CAPTURE_VERSION"
exec "$VENV/bin/python" -m isaaccapture.cloudxr.service run \
    --cloudxr-install-dir "$CXR_DIR" \
    --cloudxr-env-config "$PROJECT_DIR/config/cloudxr.env" \
    --host-client "$@"
