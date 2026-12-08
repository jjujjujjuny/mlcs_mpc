#!/usr/bin/env bash
# 메인 PC 에서 젯슨 RViz (tools/zenoh/laptop.sh 그대로: SSH 터널 + Zenoh 브리지 + rviz2 laptop.rviz)
# 제어판이 이미 브리지를 띄웠으면 그걸 같이 쓴다
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
HOST="$(cat "$REPO/tools/zenoh/.car_host" 2>/dev/null || echo 192.168.1.7)"
set +u; source "$REPO/tools/mainpc/env.sh"
exec "$REPO/tools/zenoh/laptop.sh" "$HOST" >>"${TMPDIR:-/tmp}/mlcs_rviz_main.log" 2>&1
