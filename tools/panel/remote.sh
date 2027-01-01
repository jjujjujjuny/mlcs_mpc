#!/usr/bin/env bash
# ============================================================================
#  remote.sh — 노트북 제어판(car_panel.py)이 SSH 로 부르는 젯슨 쪽 창구
#
#  사람이 직접 쓸 일은 없다. 노트북 제어판이 하나의 SSH 연결 위에서
#      ssh mlcs@<젯슨> ~/mlcs_mpc/tools/panel/remote.sh <명령> [인자]
#  로 부른다.
#
#  ★ 젯슨 부하 원칙 (2026-11-10)
#    · 조회 명령(status/lists/screen/logs)은 코어 0-3 + nice 19 로 돈다. 젯슨에는
#      isolcpus 가 없어서, 그냥 두면 솔버 코어 5 에 올라갈 수 있다.
#    · 조회는 bash·pgrep·grep 만 쓴다. 파이썬·ros2 CLI 는 기동만으로 CPU 를 먹는다.
#    · ★ 주행을 띄우는 명령(start)에는 nice·taskset 을 절대 물려주지 않는다.
#      tmux 서버가 nice 19 로 뜨면 그 안의 hmpc·솔버가 전부 최저 우선순위가 되고,
#      nice 는 root 없이 되돌릴 수 없다.
#
#  명령:
#     status              상태 key=value 줄 (제어판이 5초마다)
#     lists               맵·트랙 목록 (필요할 때만)
#     screen              tmux 'race' 화면 마지막 80줄 (그 탭을 볼 때만)
#     logs                로그 파일들 tail -F (연결 하나로 계속)
#     set <키> <값>       race.yaml 값 바꾸기 (map track v_max hyper_model obstacles log loc_odom map_pin vel_source friction steer_plan_frac wall_margin wall_margin_inner steer_gain delay_comp act_delay)
#     start bench|race|mapping|manual|pathrec
#     start trcbf|trcbf_bench <method> <v_ref> <lookahead> [시나리오|-] [reverse:=… v_dead:=… qv:=… k_alpha:=… gamma:=… noise:=iso|aniso margin:=true|false meas_rate:=5|10 noise_scale:=1.5 seed:=N tag:=AT exp:=N]
#                                                                       TRCBF / pure pursuit (drive.sh trcbf)
#     int                 tmux 'race' 에 Ctrl+C (drive.sh 가 정리하며 내린다)
#     stop                drive.sh stop + tmux 세션 정리 (강제)
#     savemap <이름>      맵핑 중 맵 저장 (백그라운드)
#     maptrack <맵>       맵으로 트랙 만들기 (백그라운드)
#     usage               drive.sh·race.sh·bat.sh 맨 위 사용법 주석 (명령어 탭을 열 때만)
#     tunnel              노트북 SSH 터널(tools/zenoh/link.sh)의 젯슨 쪽. 그 터널 sshd 만 코어 0-3·nice 19
#     autoquiet on|off    start (race·mapping·pathrec·trcbf) 때 drive.sh quiet 자동 실행 켜기/끄기
#                         (~/.mlcs_auto_quiet 파일. 인자 없으면 지금 값. 기본 끔 — 12-03)
#     quiet               지금 바로 drive.sh quiet (젯슨 VS Code·크롬·RViz 닫기 — 그 안의 Claude 도 꺼진다)
#     auto start <N> <M> [laps] [gap] [slow] [noclaude] [dry] [gate=<웨이포인트 번호>]
#                         12-18 실험 N~M 번 자동 진행 (tools/trcbf_auto.py, tmux 세션 'auto'). laps 기본 8 (1~30),
#                         gap 기본 10 s (3~300). race 가 돌고 있으면 거부. dry = 명령을 부르지 않는 시험
#                         gate=190 = 게이트 출발 (12-19: 게이트를 지날 때 run 시작, infeasible 끝도 결과로 기록)
#     auto stop           즉시 정지: 진행기 SIGTERM (halt + Ctrl+C) + 여기서도 halt, 진행기 종료
#     auto finish         지금 run 이 끝나면 멈춤
#     auto resume same|next  사람 대기 상태에서 같은 번호 다시 / 다음 번호로 계속
#     auto status         진행기 상태 파일 (~/.cache/mlcs/trcbf_auto.status) — status 에도 auto_* 로 붙는다
# ============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
YAML="$ROOT/race.yaml"
JOB_LOG=/tmp/mlcs_panel_job.log
MODE_FILE=/tmp/mlcs_panel_mode
AUTO_ST="$HOME/.cache/mlcs/trcbf_auto.status"     # 자동 진행기 상태 (tools/trcbf_auto.py 가 쓴다)
AUTO_CTL="$HOME/.cache/mlcs/trcbf_auto.ctl"       # 진행기에 보내는 명령 (stop|finish|resume same|resume next)

light () {      # 조회 명령: 코어 0-3, 최저 우선순위
    taskset -cp 0-3 $$ >/dev/null 2>&1
    renice -n 19 -p $$ >/dev/null 2>&1
}

yaml_get () {   # 최상위 키 값 (따옴표·주석 제거) — set 의 확인 출력용
    sed -n "s/^$1:[[:space:]]*//p" "$YAML" | head -1 | sed 's/[[:space:]]*#.*//; s/^"//; s/"$//'
}

# ★ status 는 5초마다 불린다. pgrep 7번 = /proc 7번 훑기 (0.28 s CPU), 줄마다 $( ) 서브셸도
#   fork 라 비싸다 (0.13 s). 프로세스 목록 한 번, yaml 은 awk 한 번, 나머지는 셸 내장만.
PROCS=""
NL=$'\n'
has () { case "$PROCS" in *"$1"*) return 0 ;; esac; return 1; }
flag () { if has "$2"; then echo "$1=1"; else echo "$1=0"; fi; }

case "${1:-}" in
status)
    light
    PROCS="$(ps -eo args=)"
    if tmux has-session -t race 2>/dev/null; then
        echo "session=1"
        m=term; [ -r "$MODE_FILE" ] && read -r m < "$MODE_FILE"; echo "mode=$m"
    else
        echo "session=0"; echo "mode="
    fi
    flag hmpc   'lib/mlcs_mpc/hmpc_node'
    flag trcbf  'lib/trcbf_ros/trcbf_node'
    if [ -e "$HOME/.mlcs_auto_quiet" ]; then echo autoquiet=1; else echo autoquiet=0; fi
    flag carto  '/lib/cartographer_ros/cartographer_node'
    flag bringup '/lib/vesc_driver/vesc_driver_node'
    flag lidar  '/lib/urg_node/'
    flag bridge 'tools/zenoh/aarch64/zenoh-bridge-ros2dds'
    if has 'mlcs_mpc/drive.sh savemap' || has 'mlcs_mpc/drive.sh maptrack'; then echo job=1; else echo job=0; fi
    c=""; [ -r /tmp/mlcs_carto_mode ] && read -r c < /tmp/mlcs_carto_mode; echo "carto_mode=$c"
    read -r l _ < /proc/loadavg; echo "load=$l"
    # 12-19 자동 진행기 (tools/trcbf_auto.py) — 상태 파일 그대로 auto_ 를 붙여서
    case "$NL$PROCS" in *"$NL"python3\ tools/trcbf_auto.py*) echo auto_alive=1 ;; *) echo auto_alive=0 ;; esac
    if [ -r "$AUTO_ST" ]; then while IFS= read -r l; do [ -n "$l" ] && echo "auto_$l"; done < "$AUTO_ST"; fi
    awk '
        /^(map|track|obstacles|log|drive|loc_odom|map_pin|source|vel_source):/ {
            k=$1; sub(":","",k); v=$0; sub(/^[^:]*:[ \t]*/,"",v); sub(/[ \t]*#.*/,"",v); gsub(/"/,"",v)
            if (!(k in seen)) { print k "=" v; seen[k]=1 } }
        /^  v_max:/ && !vm { v=$2; print "v_max=" v; vm=1 }
        /^  hyper_model:/ && !hm { v=$0; sub(/^[^:]*:[ \t]*/,"",v); sub(/[ \t]*#.*/,"",v); gsub(/["\047]/,"",v); print "hyper_model=" v; hm=1 }
        /^  delay_comp:/ && !dc { v=$2; print "delay_comp=" v; dc=1 }
        /^  act_delay:/ && !ad { v=$2; print "act_delay=" v; ad=1 }
        /^  friction:/ && !fr { v=$2; print "friction=" v; fr=1 }
        /^  steer_plan_frac:/ && !sp { v=$2; print "steer_plan_frac=" v; sp=1 }
        /^  wall_margin:/ && !wm { v=$2; print "wall_margin=" v; wm=1 }
        /^  wall_margin_inner:/ && !wi { v=$2; print "wall_margin_inner=" v; wi=1 }
        /^  steer_map_act:/ && !sg { v=$0; sub(/.*,[ \t]*/,"",v); sub(/\].*/,"",v); printf "steer_gain=%.2f\n", v/0.3776; sg=1 }
        END { if (!sg) print "steer_gain=1.00" }' "$YAML"
    ;;
lists)
    light
    echo "maps=$(ls -t "$ROOT"/maps/*.pbstream 2>/dev/null | xargs -r -n1 basename | sed 's/\.pbstream$//' | paste -sd,)"
    echo "tracks=$(cd "$ROOT/lab_map/data/tracks" 2>/dev/null && ls -td -- */ | tr -d / | paste -sd,)"
    echo "hyper_models=$(cd "$ROOT/src/mlcs_mpc/config/hyper" 2>/dev/null && ls -- *.npz 2>/dev/null | paste -sd,)"
    echo "trcbf_scenarios=$(cd "$ROOT/src/trcbf_ros/config" 2>/dev/null && ls scenario_*.yaml | sed 's/^scenario_//; s/\.yaml$//' | paste -sd,)"
    # 안전 필터 solver (12-31 부터 모든 방법이 Clarabel 을 바로 부른다, cvxpy 안 씀 — 파이썬을 띄우지 않고 설치 폴더만 본다)
    #   ★ 12-03: ls -d 는 경로 하나라도 없으면 실패라 '없음' 으로 잘못 나왔다 → 하나라도 있으면 1
    c=0; for d in "$HOME"/.local/lib/python3*/site-packages/clarabel /usr/lib/python3/dist-packages/clarabel /usr/local/lib/python3*/dist-packages/clarabel; do [ -d "$d" ] && c=1; done; echo "clarabel=$c"
    ;;
usage)
    light
    # 각 스크립트 첫 줄(#!) 다음부터 주석이 끝날 때까지. 탭에 옮겨 적지 않고 여기서 읽는다
    for f in drive.sh race.sh bat.sh; do
        echo "@@@ $f"
        awk 'NR==1{next} /^#/{print; next} {exit}' "$ROOT/$f"
    done
    ;;
tunnel)
    # ★ link.sh 의 'ssh -L ... remote.sh tunnel' 로만 불린다. $PPID = 바로 이 터널 연결의 sshd.
    #   (sshd 는 소켓 정보를 사용자에게 안 보여 줘서 ss 로는 어느 sshd 가 터널인지 모른다 — 실측.
    #    이름으로 고르면 제어판 명령용 sshd 를 잘못 집을 수 있고, 그러면 start 가 nice 19 를 물려준다)
    taskset -acp 0-3 "$PPID" >/dev/null 2>&1
    renice -n 19 -p "$PPID" >/dev/null 2>&1
    light
    # 연결이 끊기면 echo 가 SIGPIPE 로 끝나 남지 않는다 (sleep 만 두면 고아로 남는다)
    while sleep 5; do echo || exit 0; done
    ;;
screen)
    light
    tmux capture-pane -p -J -S -80 -t race 2>/dev/null || echo "(젯슨에 실행 중인 화면 없음)"
    ;;
logs)
    light
    # tail -F: 파일이 나중에 생기거나 drive.sh 가 새 실행마다 링크를 바꿔도 따라간다
    exec tail -n 60 -F /tmp/mlcs_hmpc.log /tmp/mlcs_hmpc_worker.log /tmp/mlcs_cartographer.log \
        /tmp/mlcs_lidar.log /tmp/mlcs_bringup.log /tmp/mlcs_bridge.log /tmp/mlcs_relocalize.log \
        "$JOB_LOG" 2>/dev/null
    ;;
set)
    k="${2:-}"; v="${3:-}"
    # 값은 제어판이 고른 것이지만, SSH 로 들어오는 문자열이라 형식을 다시 묶는다
    case "$k" in
        map|track) [[ "$v" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "✗ 이름 형식: $v"; exit 1; }
                   sed -i -E "s/^($k:[[:space:]]*)\"[^\"]*\"/\1\"$v\"/" "$YAML" ;;
        obstacles) [[ "$v" =~ ^(off|watch|lidar|learn)$ ]] || { echo "✗ obstacles: $v"; exit 1; }
                   sed -i -E "s/^(obstacles:[[:space:]]*)[a-z]+/\1$v/" "$YAML" ;;
        loc_odom)  [[ "$v" =~ ^(off|ekf|strict)$ ]] || { echo "✗ loc_odom: $v"; exit 1; }
                   if grep -q '^loc_odom:' "$YAML"; then sed -i -E "s/^(loc_odom:[[:space:]]*)[a-z]+/\1$v/" "$YAML"
                   else printf '\nloc_odom: %s\n' "$v" >> "$YAML"; fi ;;
        vel_source) [[ "$v" =~ ^(sensor|kf)$ ]] || { echo "✗ vel_source: $v"; exit 1; }
                   if grep -q '^vel_source:' "$YAML"; then sed -i -E "s/^(vel_source:[[:space:]]*)[a-z]+/\1$v/" "$YAML"
                   else printf '\nvel_source: %s\n' "$v" >> "$YAML"; fi ;;
        map_pin)   [[ "$v" =~ ^(true|false)$ ]] || { echo "✗ map_pin: $v"; exit 1; }
                   if grep -q '^map_pin:' "$YAML"; then sed -i -E "s/^(map_pin:[[:space:]]*)[a-z]+/\1$v/" "$YAML"
                   else printf '\nmap_pin: %s\n' "$v" >> "$YAML"; fi ;;
        log)       [[ "$v" =~ ^[A-Za-z0-9_-]*$ ]] || { echo "✗ log 형식: $v"; exit 1; }
                   [ -n "$v" ] || v="''"
                   sed -i -E "s/^(log:[[:space:]]*)[^[:space:]#]+/\1$v/" "$YAML" ;;
        v_max)     [[ "$v" =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "✗ v_max: $v"; exit 1; }
                   sed -i -E "s/^(  v_max:[[:space:]]*)[0-9.]+/\1$v/" "$YAML" ;;
        friction)  [[ "$v" =~ ^0\.[0-9]+$ ]] || { echo "✗ friction (0.2~0.6): $v"; exit 1; }
                   awk -v x="$v" 'BEGIN{exit !(x >= 0.2 && x <= 0.6)}' || { echo "✗ friction (0.2~0.6): $v"; exit 1; }
                   sed -i -E "s/^(  friction:[[:space:]]*)[0-9.]+/\1$v/" "$YAML" ;;
        steer_gain)
                   [[ "$v" =~ ^([12](\.[0-9]+)?|3(\.0+)?)$ ]] || { echo "✗ steer_gain (1.0~3.0): $v"; exit 1; }
                   awk -v x="$v" 'BEGIN{exit !(x >= 1.0 && x <= 3.0)}' || { echo "✗ steer_gain (1.0~3.0): $v"; exit 1; }
                   act=$(awk -v g="$v" 'BEGIN{printf "[0.0, %.4f, %.4f, %.4f]", 0.2021*g, 0.2972*g, 0.3776*g}')
                   if grep -qE "^  steer_map_act:" "$YAML"; then sed -i -E "s/^(  steer_map_act:[[:space:]]*)\[[^]]*\]/\1$act/" "$YAML"
                   else sed -i -E "0,/^hmpc:/s//hmpc:\n  steer_map_cmd: [0.0, 0.2, 0.3, 0.4]\n  steer_map_act: $act/" "$YAML"; fi ;;
        wall_margin|wall_margin_inner)
                   # wall_margin 0~0.60, wall_margin_inner 는 -1 (끔) 또는 0~0.60 (11-26 O자 트랙 0.10)
                   [[ "$v" =~ ^-?[01](\.[0-9]+)?$ ]] || { echo "✗ $k: $v"; exit 1; }
                   awk -v x="$v" -v k="$k" 'BEGIN{exit !((x >= 0 && x <= 0.60) || (k == "wall_margin_inner" && x == -1))}' \
                       || { echo "✗ $k (0~0.60, 코너 안쪽은 -1 = 끔): $v"; exit 1; }
                   grep -qE "^  $k:" "$YAML" || { echo "✗ race.yaml 에 $k 줄이 없습니다"; exit 1; }
                   sed -i -E "s/^(  $k:[[:space:]]*)-?[0-9.]+/\1$v/" "$YAML" ;;
        steer_plan_frac)
                   [[ "$v" =~ ^(0\.[5-9][0-9]*|1(\.0+)?)$ ]] || { echo "✗ steer_plan_frac (0.5~1.0): $v"; exit 1; }
                   if grep -qE "^  steer_plan_frac:" "$YAML"; then sed -i -E "s/^(  steer_plan_frac:[[:space:]]*)[0-9.]+/\1$v/" "$YAML"
                   else sed -i -E "0,/^hmpc:/s//hmpc:\n  steer_plan_frac: $v/" "$YAML"; fi ;;
        delay_comp|act_delay)
                   if [ "$k" = delay_comp ]; then [[ "$v" =~ ^(true|false)$ ]] || { echo "✗ delay_comp: $v"; exit 1; }
                   else [[ "$v" =~ ^0(\.[0-9]+)?$ ]] || { echo "✗ act_delay (0~0.2 s): $v"; exit 1; }; fi
                   # hmpc: 아래 두 칸 들여쓴 키. 없으면 hmpc: 바로 아래에 넣는다
                   if grep -qE "^  $k:" "$YAML"; then sed -i -E "s/^(  $k:[[:space:]]*)[^[:space:]#]+/\1$v/" "$YAML"
                   else sed -i -E "0,/^hmpc:/s//hmpc:\n  $k: $v/" "$YAML"; fi ;;
        hyper_model)
                   # 12-03: '' (또는 "''") = 상수 MPC, 아니면 src/mlcs_mpc/config/hyper/<이름>.npz. 다음 시작부터 적용
                   [ "$v" = "''" ] && v=""
                   if [ -n "$v" ]; then
                       [[ "$v" =~ ^src/mlcs_mpc/config/hyper/[A-Za-z0-9_.-]+\.npz$ ]] || { echo "✗ hyper_model 형식: $v"; exit 1; }
                       [ -f "$ROOT/$v" ] || { echo "✗ hyper_model 파일 없음: $v"; exit 1; }
                       q="\"$v\""
                   else
                       q="''"
                   fi
                   grep -qE "^  hyper_model:" "$YAML" || { echo "✗ race.yaml 에 hyper_model 줄이 없습니다"; exit 1; }
                   sed -i -E "0,/^  hyper_model:/s@^(  hyper_model:[[:space:]]*)(\"[^\"]*\"|'[^']*'|[^[:space:]#]*)@\1$q@" "$YAML" ;;
        *) echo "✗ 바꿀 수 없는 키: $k"; exit 1 ;;
    esac
    [ "$k" = steer_gain ] && { echo "✓ steer_gain = $v ($(sed -n 's/^  steer_map_act:[[:space:]]*//p' "$YAML" | head -1))"; exit 0; }
    echo "✓ $k = $(case "$k" in v_max|hyper_model|friction|steer_plan_frac|wall_margin|wall_margin_inner|delay_comp|act_delay) sed -n "s/^  $k:[[:space:]]*\([^[:space:]#]*\).*/\1/p" "$YAML" | head -1 ;; *) yaml_get "$k" ;; esac)"
    ;;
start)
    # ★ light 를 부르지 않는다 (위 원칙)
    # 안전장치: 이 셸이 nice 상태면 tmux 서버·hmpc·솔버가 그걸 물려받는다 — 띄우지 않는다
    if [ "$(nice)" != 0 ]; then
        echo "✗ 명령 연결이 nice $(nice) 상태입니다 — 주행을 띄우지 않습니다. 제어판을 닫고 다시 여세요"; exit 1
    fi
    what="${2:-}"
    # 12-19: 자동 진행기가 돌면 손으로 띄우지 않는다 (진행기는 MLCS_AUTO=1 로 부른다)
    if [ "${MLCS_AUTO:-}" != 1 ] && pgrep -f '^python3 [^ ]*tools/trcbf_auto\.py' >/dev/null 2>&1; then
        echo "✗ 자동 진행이 돌고 있습니다 — remote.sh auto stop 먼저"; exit 1
    fi
    case "$what" in
        bench)   cmd="MLCS_RACE_BENCH=1 ./race.sh" ;;
        race)    cmd="./race.sh" ;;
        mapping) cmd="./drive.sh mapping" ;;
        manual)  cmd="./drive.sh joy" ;;
        pathrec) cmd="./drive.sh pathrec" ;;
        trcbf|trcbf_bench)
            # start trcbf[_bench] <method> <v_ref> <lookahead>  (11-30 HAN 연구원님 TRCBF / pure pursuit)
            # 7번째부터 (12-01): reverse:=true|false v_dead:=<m/s> qv:=true|false k_alpha:=<1/s>. 시나리오 없으면 6번째에 '-'
            tm="${3:-none}"; tv="${4:-0.5}"; tl="${5:-0.67}"; ts="${6:-}"; [ "$ts" = - ] && ts=""
            tx=""; tt=""; tseed=""; tutag=""; texp=""
            for a in "${@:7}"; do
                case "$a" in        # 12-18: seed·tag·exp 는 따로 (tag 는 앞머리, exp 는 기록용)
                    seed:=*) tseed="${a#*:=}"; [[ "$tseed" =~ ^[0-9]{1,2}$ ]] || { echo "✗ $a (0~99)"; exit 1; }; continue ;;
                    tag:=*)  tutag="${a#*:=}"; [[ "$tutag" =~ ^[A-Za-z0-9_]{1,12}$ ]] || { echo "✗ $a (영문·숫자·_ 12 자)"; exit 1; }; continue ;;
                    exp:=*)  texp="${a#*:=}"; [[ "$texp" =~ ^[0-9]{1,2}$ ]] || { echo "✗ $a"; exit 1; }; continue ;;
                esac
                case "$a" in
                    reverse:=true|reverse:=false|qv:=true|qv:=false) ;;
                    gamma:=0.95|gamma:=0.99) ;;
                    noise:=iso|noise:=aniso) ;;
                    margin:=true|margin:=false) ;;
                    meas_rate:=10|meas_rate:=5) ;;              # 01-01 시험: 측정 주기 [Hz]
                    noise_scale:=*)                             # 01-01 시험: 주입 noise 표준편차의 배율
                        x="${a#*:=}"
                        [[ "$x" =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$x" 'BEGIN{exit !(x >= 0.5 && x <= 2)}' \
                            || { echo "✗ $a (0.5~2)"; exit 1; } ;;
                    gate_start:=true|gate_start:=false) ;;      # 12-19 게이트 출발 (trcbf_node 머리말)
                    gate_idx:=*) [[ "${a#*:=}" =~ ^[0-9]{1,4}$ ]] || { echo "✗ $a (웨이포인트 번호)"; exit 1; } ;;
                    gate_speed_frac:=*|gate_half_width:=*|gate_timeout:=*)
                        x="${a#*:=}"
                        [[ "$x" =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$x" 'BEGIN{exit !(x > 0 && x <= 300)}' \
                            || { echo "✗ $a (양수)"; exit 1; } ;;
                    v_dead:=*|k_alpha:=*)
                        x="${a#*:=}"
                        [[ "$x" =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$x" 'BEGIN{exit !(x <= 20)}' \
                            || { echo "✗ $a (숫자)"; exit 1; } ;;
                    *) echo "✗ trcbf 인자: $a (reverse qv v_dead k_alpha gamma noise margin meas_rate noise_scale seed tag exp gate_* 만)"; exit 1 ;;
                esac
                tx="$tx $a"
                case "$a" in        # 로그 tag 에 기본 (조합 C) 과 다른 것만
                    reverse:=false) tt="${tt}_norev" ;;
                    qv:=false)      tt="${tt}_noqv" ;;
                    v_dead:=0|v_dead:=0.0*) [[ "${a#*:=}" =~ ^0(\.0*)?$ ]] && tt="${tt}_nodb" ;;
                    k_alpha:=*)     [[ "${a#*:=}" =~ ^1(\.0*)?$ ]] || tt="${tt}_ka${a#*:=}" ;;
                    gamma:=0.99)    tt="${tt}_g99" ;;
                    noise:=aniso)   tt="${tt}_aniso" ;;
                    margin:=true)   tt="${tt}_margin" ;;
                    meas_rate:=5)   tt="${tt}_m5" ;;
                    noise_scale:=*) [[ "${a#*:=}" =~ ^1(\.0*)?$ ]] || tt="${tt}_n${a#*:=}" ;;
                esac
            done
            [[ "$ts" =~ ^[a-z0-9_]*$ ]] || { echo "✗ scenario: $ts"; exit 1; }
            [ -z "$ts" ] || [ -f "$ROOT/src/trcbf_ros/config/scenario_$ts.yaml" ] || { echo "✗ 시나리오 파일 없음: scenario_$ts.yaml"; exit 1; }
            [[ "$tm" =~ ^(none|nominal|trcbf|ball|mrcbf|cccbf|cccbf_eta|bcbf)$ ]] || { echo "✗ method: $tm"; exit 1; }
            [[ "$tv" =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$tv" 'BEGIN{exit !(x >= 0.2 && x <= 1.5)}' \
                || { echo "✗ v_ref (0.2~1.5): $tv"; exit 1; }
            [[ "$tl" =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v x="$tl" 'BEGIN{exit !(x >= 0.3 && x <= 2.0)}' \
                || { echo "✗ lookahead (0.3~2.0): $tl"; exit 1; }
            ttag="${texp:+e${texp}_}${tutag:+${tutag}_}${ts:+${ts}_}${tm}_v${tv}_L${tl}${tt}"
            cmd="./drive.sh trcbf method:=$tm v_ref:=$tv lookahead:=$tl tag:=$ttag"
            [ -n "$ts" ] && cmd="$cmd scenario:=$ts"
            [ -n "$tseed" ] && cmd="$cmd seed:=$tseed"
            cmd="$cmd$tx"
            [ "$what" = trcbf_bench ] && cmd="$cmd bench:=true"
            # 12-18: 세션 기록 — run 마다 한 줄 (~/mlcs_data/trcbf/session_<날짜>.tsv). 노드 csv·json 은 그대로 따로 남는다
            mkdir -p "$HOME/mlcs_data/trcbf"
            SIDX="$HOME/mlcs_data/trcbf/session_$(date +%Y%m%d).tsv"
            [ -f "$SIDX" ] || printf 'time\texp\tmode\tmethod\tscenario\tv_ref\tlookahead\tseed\tuser_tag\topts\ttag\tgit\tpanel_log\tcmd\n' > "$SIDX"
            printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$(date +%H:%M:%S)" "${texp:--}" "$what" "$tm" "${ts:--}" "$tv" "$tl" \
                "${tseed:--}" "${tutag:--}" "${tx# }" "$ttag" "$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null)" \
                "panel_$(date +%Y%m%d_%H%M%S)_$what.log" "$cmd" >> "$SIDX" ;;
        *) echo "✗ start bench|race|mapping|manual|pathrec|trcbf|trcbf_bench"; exit 1 ;;
    esac
    if tmux has-session -t race 2>/dev/null; then
        # 끝나고 화면만 남은 세션(mode=ended)은 치우고 새로 시작한다
        m=""; [ -r "$MODE_FILE" ] && read -r m < "$MODE_FILE"
        if [ "$m" = ended ]; then
            tmux kill-session -t race
        else
            echo "✗ 이미 실행 중입니다 (${m:-터미널}) — 먼저 정지하세요"; exit 1
        fi
    fi
    # 주행·맵핑은 젯슨 데스크톱의 무거운 프로그램 (VS Code·크롬·RViz) 을 먼저 닫는다 — CPU 를 주행에 (2026-11-12)
    # ★ 12-03: 자동 끄기는 켰을 때만 (~/.mlcs_auto_quiet 있으면). 기본 끔 — 제어판 체크 / remote.sh autoquiet on|off
    if [ -e "$HOME/.mlcs_auto_quiet" ] && { [ "$what" = race ] || [ "$what" = mapping ] || [ "$what" = pathrec ] || [ "$what" = trcbf ]; }; then
        "$ROOT/drive.sh" quiet 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | tail -2
    fi
    echo "$what" > "$MODE_FILE"
    # ★ 끝나면 MODE_FILE 에 ended — tmux 로는 '돌고 있음'과 '프롬프트만 남음'이 구분되지 않는다 (실측)
    # ★ 2026-11-13: 화면 출력을 파일에도 남긴다 (script — 터미널은 그대로라 Ctrl+C·색 동작이 같다).
    #   예전엔 tmux 화면만 있어서, 시작하자마자 끝나면 이유를 볼 수 없었다. 마지막 실행 = ~/mlcs_data/logs/panel_last.log
    SCREEN_LOG="$HOME/mlcs_data/logs/panel_$(date +%Y%m%d_%H%M%S)_$what.log"
    mkdir -p "$HOME/mlcs_data/logs"
    ln -sfn "$SCREEN_LOG" "$HOME/mlcs_data/logs/panel_last.log"
    tmux new -d -s race "cd '$ROOT' && script -q -f -e -c \"$cmd\" '$SCREEN_LOG'; echo \"[종료 코드 \$?]\" | tee -a '$SCREEN_LOG'; echo ended > '$MODE_FILE'; echo; echo '[끝남 — 노트북 제어판에서 새로 시작할 수 있습니다]'; exec bash -l"
    echo "✓ 시작: $what"
    ;;
auto)
    # 12-19: 12-18 최종 세션 자동 진행 (tools/trcbf_auto.py). ★ light 를 부르지 않는다 — start 는 주행을 띄우는 쪽
    race_active () {    # race 세션이 있고 끝난 상태 (ended) 가 아님
        tmux has-session -t race 2>/dev/null || return 1
        local m=""; [ -r "$MODE_FILE" ] && read -r m < "$MODE_FILE"
        [ "$m" != ended ]
    }
    # ★ ^python3 — tmux 의 sh -c '… python3 tools/trcbf_auto.py …' 줄은 빼고 파이썬 프로세스만
    auto_pids () { pgrep -f '^python3 [^ ]*tools/trcbf_auto\.py' 2>/dev/null; }
    auto_dry () { pgrep -af '^python3 [^ ]*tools/trcbf_auto\.py' 2>/dev/null | grep -q -- ' --dry'; }
    mkdir -p "$HOME/.cache/mlcs"
    case "${2:-}" in
    start)
        if [ "$(nice)" != 0 ]; then
            echo "✗ 명령 연결이 nice $(nice) 상태입니다 — 자동 진행을 띄우지 않습니다. 제어판을 닫고 다시 여세요"; exit 1
        fi
        an="${3:-}"; am="${4:-}"; al="${5:-8}"; ag="${6:-10}"; fl=""; dry=0
        nx=$(cd "$ROOT/tools/panel" && python3 -B -c 'import exp_1218 as X; print(X.N_EXP)' 2>/dev/null); np=""
        [[ "$nx" =~ ^[0-9]{1,2}$ ]] || { echo "✗ 실험 표 (tools/panel/exp_1218.py) 를 못 읽음"; exit 1; }
        [[ "$an" =~ ^[0-9]{1,2}$ ]] && [ "$an" -ge 1 ] && [ "$an" -le "$nx" ] || { echo "✗ 시작 번호 (1~$nx): $an"; exit 1; }
        [[ "$am" =~ ^[0-9]{1,2}$ ]] && [ "$am" -ge 1 ] && [ "$am" -le "$nx" ] || { echo "✗ 끝 번호 (1~$nx): $am — 제어판 (노트북) 이 옛 버전?"; exit 1; }
        [ "$an" -le "$am" ] || { echo "✗ 시작 번호 $an > 끝 번호 $am"; exit 1; }
        [[ "$al" =~ ^[0-9]{1,2}$ ]] && [ "$al" -ge 1 ] && [ "$al" -le 30 ] || { echo "✗ 바퀴 수 (1~30): $al"; exit 1; }
        [[ "$ag" =~ ^[0-9]{1,3}$ ]] && [ "$ag" -ge 3 ] && [ "$ag" -le 300 ] || { echo "✗ 간격 (3~300 s): $ag"; exit 1; }
        for a in "${@:7}"; do
            case "$a" in
                slow) fl="$fl --slow" ;;
                noclaude) fl="$fl --no-claude" ;;
                dry) fl="$fl --dry"; dry=1 ;;
                gate=*) [[ "${a#gate=}" =~ ^[0-9]{1,4}$ ]] || { echo "✗ $a (gate=<웨이포인트 번호>)"; exit 1; }
                        fl="$fl --gate ${a#gate=}" ;;
                nexp=*) np="${a#nexp=}" ;;
                *) echo "✗ auto start 옵션: $a (slow noclaude dry gate=N nexp=N 만)"; exit 1 ;;
            esac
        done
        # 12-31: 제어판의 실험 표와 젯슨의 표가 같은지 (번호 → 방법이 달라지면 안 된다)
        [ "$np" = "$nx" ] || { echo "✗ 제어판의 실험 수 '${np:-없음}' ≠ 젯슨 $nx — 노트북을 같은 커밋으로 맞추고 BCBF 값을 확인하세요 (터미널에서 직접이면 nexp=$nx 를 붙인다)"; exit 1; }
        if [ -n "$(auto_pids)" ]; then echo "✗ 자동 진행이 이미 돌고 있습니다 — auto stop 먼저"; exit 1; fi
        if pgrep -f 'remote\.sh auto stop' >/dev/null 2>&1; then
            echo "✗ 이전 자동 진행을 아직 정리 중입니다 — 몇 초 뒤 다시 누르세요"; exit 1
        fi
        if [ "$dry" = 0 ] && race_active; then
            m=""; [ -r "$MODE_FILE" ] && read -r m < "$MODE_FILE"
            echo "✗ race 세션이 실행 중입니다 (${m:-터미널}) — 먼저 정지하세요"; exit 1
        fi
        tmux kill-session -t auto 2>/dev/null     # 끝난 세션 찌꺼기
        rm -f "$AUTO_CTL"
        # ★ 진행기가 비정상으로 죽으면 (종료 코드 ≠ 0, SIGKILL 포함) 여기서 halt + Ctrl+C. dry 는 아무것도 안 부른다
        safe=""
        [ "$dry" = 0 ] && safe="if [ \$rc -ne 0 ]; then echo '[진행기 비정상 종료 — halt + Ctrl+C]'; ./drive.sh halt; tmux send-keys -t race C-c; fi;"
        tmux new -d -s auto "cd '$ROOT' && python3 tools/trcbf_auto.py $an $am --laps $al --gap $ag$fl 2>>'$HOME/.cache/mlcs/trcbf_auto.err'; rc=\$?; $safe echo \"[진행기 종료 코드 \$rc]\"; sleep 30"
        echo "✓ 자동 진행 시작: $an~$am 번, $al 바퀴, 간격 $ag s${fl:+ ($fl )}"
        ;;
    stop)
        echo stop > "$AUTO_CTL"
        pids="$(auto_pids)"; isdry=0; auto_dry && isdry=1
        [ -n "$pids" ] && kill -TERM $pids 2>/dev/null        # 진행기: Stop → halt → Ctrl+C → 내려갈 때까지
        if [ "$isdry" = 0 ] || race_active; then
            # 진행기와 상관없이 여기서도 바로 세운다. 진행 중인 출발 신호 발행부터 끊는다
            pkill -f "$ROOT/drive.sh go" 2>/dev/null
            pkill -f 'topic pub .*/mpc/enabled std_msgs/msg/Bool {data: true}' 2>/dev/null
            "$ROOT/drive.sh" halt 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | tail -1
        fi
        # ★ 12-19: 예전엔 여기서 '아무' 진행기 (auto_pids) 가 사라지길 기다렸다. [끝] 직후 사용자가 새 진행기를
        #   켜면 그 새 진행기를 기다리다 60 s 뒤 SIGKILL + race Ctrl+C 해 버렸다 (3 번 17:54, 6 번 18:12 — 기록 없이 죽음).
        #   이제 정지 명령을 받은 그 pid 들만 기다리고, 그것들만 죽인다.
        alive_old () { local p; for p in $pids; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
        for _ in $(seq 1 120); do [ -z "$(alive_old)" ] && break; sleep 0.5; done
        left="$(alive_old)"
        if [ -n "$left" ]; then
            echo "진행기가 60 s 안에 안 끝남 → 강제 종료"
            kill -KILL $left 2>/dev/null
            race_active && tmux send-keys -t race C-c
        fi
        [ -z "$(auto_pids)" ] && tmux kill-session -t auto 2>/dev/null
        echo "✓ 자동 진행 정지$( [ "$isdry" = 1 ] && echo ' (dry)')"
        ;;
    finish)
        [ -n "$(auto_pids)" ] || { echo "✗ 자동 진행이 돌고 있지 않습니다"; exit 1; }
        echo finish > "$AUTO_CTL"; echo "✓ 이번 run 이 끝나면 멈춥니다"
        ;;
    resume)
        w="${3:-}"
        [[ "$w" =~ ^(same|next)$ ]] || { echo "✗ auto resume same|next"; exit 1; }
        [ -n "$(auto_pids)" ] || { echo "✗ 자동 진행이 돌고 있지 않습니다"; exit 1; }
        grep -qx 'wait=1' "$AUTO_ST" 2>/dev/null || { echo "✗ 사람 대기 상태가 아닙니다"; exit 1; }
        echo "resume $w" > "$AUTO_CTL"; echo "✓ $( [ "$w" = same ] && echo '같은 번호 다시' || echo '다음 번호로 계속')"
        ;;
    status)
        light
        if [ -n "$(auto_pids)" ]; then echo "alive=1"; else echo "alive=0"; fi
        [ -r "$AUTO_ST" ] && cat "$AUTO_ST"
        ;;
    *) echo "✗ auto start|stop|finish|resume|status"; exit 1 ;;
    esac
    ;;
autoquiet)
    case "${2:-}" in
        on)  touch "$HOME/.mlcs_auto_quiet"; echo "✓ 주행 시작 때 VS Code·크롬 자동 끄기: 켬" ;;
        off) rm -f "$HOME/.mlcs_auto_quiet"; echo "✓ 주행 시작 때 VS Code·크롬 자동 끄기: 끔" ;;
        *)   [ -e "$HOME/.mlcs_auto_quiet" ] && echo "켬" || echo "끔" ;;
    esac
    ;;
quiet)
    "$ROOT/drive.sh" quiet 2>&1 | sed 's/\x1b\[[0-9;]*m//g'
    ;;
int)
    tmux send-keys -t race C-c 2>/dev/null && echo "✓ Ctrl+C 보냄 — 정리하며 내려갑니다" \
        || echo "✗ 실행 중인 화면이 없습니다"
    ;;
stop)
    "$ROOT/drive.sh" stop
    tmux kill-session -t race 2>/dev/null
    rm -f "$MODE_FILE"
    echo "✓ 정지·종료"
    ;;
savemap|maptrack)
    n="${2:-}"
    [[ "$n" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "✗ 이름 형식: $n (영문·숫자·_-)"; exit 1; }
    if pgrep -f 'mlcs_mpc/drive.sh (savemap|maptrack)' >/dev/null 2>&1; then
        echo "✗ 이전 작업이 아직 돕니다"; exit 1
    fi
    { echo; echo "=== $(date +%H:%M:%S) $1 $n ==="; } >> "$JOB_LOG"
    # 맵 저장·트랙 만들기는 주행 중이 아닐 때 쓴다. 그래도 코어 0-3 에서 돌린다
    nohup taskset -c 0-3 "$ROOT/drive.sh" "$1" "$n" >> "$JOB_LOG" 2>&1 < /dev/null &
    echo "✓ $1 $n 시작 — '작업' 로그 탭에서 진행 확인"
    ;;
*)
    # 머리 주석 전체 (3번째 줄부터 닫는 ==== 줄 전까지) — 줄 번호를 박으면 명령이 늘 때 잘린다
    awk 'NR>=3 && /^# =+$/ {exit} NR>=3' "$0" | sed 's/^# \{0,1\}//'
    exit 1
    ;;
esac
