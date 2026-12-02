#!/usr/bin/env bash
# 실제 하드웨어 측정 기록용 (앱이 실행 중인 UNO Q 보드 위에서 실행).
# 앱의 WebSocket 스트림에서 연속 N개 스캔을 받아 저장하고, 각도별 거리·유효 여부·시간을 출력합니다.
# App Lab과 같은 실행 환경(이미지)을 사용합니다.
set -euo pipefail
APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RADAR_APP_IMAGE:-$(docker images --format '{{.Repository}}:{{.Tag}}' ghcr.io/arduino/app-bricks/python-apps-base | head -n1)}"
docker run --rm --network host -u "$(id -u):$(id -g)" -v "$APP_DIR:/app" -w /app --entrypoint python3 "$IMAGE" \
  /app/tests/hardware/capture_live.py "$@"
