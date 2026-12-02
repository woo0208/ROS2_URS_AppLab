#!/usr/bin/env bash
# 보드 쪽 자동 시험 (UNO Q 보드 위에서 실행).
# 앱이 실제로 돌아가는 App Lab Python 실행 환경(이미지)을 그대로 써서, 실제 배포되는 Python·websockets
# 버전으로 시험합니다. 센서 등 하드웨어는 필요 없습니다.
set -euo pipefail
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RADAR_APP_IMAGE:-$(docker images --format '{{.Repository}}:{{.Tag}}' ghcr.io/arduino/app-bricks/python-apps-base | head -n1)}"
[ -n "$IMAGE" ] || { echo "App Lab runtime image not found; start any App once in App Lab." >&2; exit 1; }
echo "== Python syntax"; python3 -m py_compile "$APP_DIR"/python/*.py
echo "== Unit tests in $IMAGE"
docker run --rm --network none -u "$(id -u):$(id -g)" -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$APP_DIR:/app:ro" --entrypoint python3 "$IMAGE" /app/tests/board/test_board_stack.py "$@"
