#!/usr/bin/env bash
# Board-side tests (run ON the UNO Q). Uses the App Lab Python runtime image that the App itself
# runs in, so the tested Python/websockets versions are the deployed ones. No hardware needed.
set -euo pipefail
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RADAR_APP_IMAGE:-$(docker images --format '{{.Repository}}:{{.Tag}}' ghcr.io/arduino/app-bricks/python-apps-base | head -n1)}"
[ -n "$IMAGE" ] || { echo "App Lab runtime image not found; start any App once in App Lab." >&2; exit 1; }
echo "== Python syntax"; python3 -m py_compile "$APP_DIR"/python/*.py
echo "== Unit tests in $IMAGE"
docker run --rm --network none -u "$(id -u):$(id -g)" -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$APP_DIR:/app:ro" --entrypoint python3 "$IMAGE" /app/tests/board/test_board_stack.py "$@"
