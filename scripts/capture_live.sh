#!/usr/bin/env bash
# Hardware evidence capture (run ON the UNO Q while the App is running): records N consecutive
# live scans from the App's WebSocket stream using the App Lab runtime image.
set -euo pipefail
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RADAR_APP_IMAGE:-$(docker images --format '{{.Repository}}:{{.Tag}}' ghcr.io/arduino/app-bricks/python-apps-base | head -n1)}"
docker run --rm --network host -u "$(id -u):$(id -g)" -v "$APP_DIR:/app" -w /app --entrypoint python3 "$IMAGE" \
  /app/tests/hardware/capture_live.py "$@"
