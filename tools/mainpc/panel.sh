#!/usr/bin/env bash
# 메인 PC 에서 젯슨 제어판 (tools/panel/car_panel.py, 노트북과 같은 파일) — 바탕화면 바로가기가 부른다
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
HOST="$(cat "$REPO/tools/zenoh/.car_host" 2>/dev/null || echo 192.168.1.7)"
LOG="${TMPDIR:-/tmp}/mlcs_panel_main.log"
if ! ping -c1 -W2 "$HOST" >/dev/null 2>&1; then
    notify-send "젯슨 제어판" "젯슨($HOST)에 닿지 않습니다 — 젯슨 전원·공유기 확인" 2>/dev/null
    echo "젯슨($HOST)에 닿지 않습니다" >&2; exit 1
fi
set +u; source "$REPO/tools/mainpc/env.sh"
# 배터리 표시용 vesc_msgs (setup.sh 가 빌드, 저장소 밖)
[ -f "$HOME/.local/share/mlcs/panel_msgs/install/setup.bash" ] && source "$HOME/.local/share/mlcs/panel_msgs/install/setup.bash"
cd "$REPO" && exec python "$REPO/tools/panel/car_panel.py" "$HOST" >>"$LOG" 2>&1
