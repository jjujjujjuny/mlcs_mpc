#!/usr/bin/env bash
# ============================================================================
#  setup.sh — 메인 PC (Ubuntu 20.04 + ROS 1 Noetic) 에 젯슨 제어판·RViz 를 한 번 설치한다.
#  sudo 는 필요 없다. 모두 사용자 폴더에 깔리고 ROS 1 은 건드리지 않는다. 자세한 것은 README.md.
#
#     tools/mainpc/setup.sh            처음 한 번 (20~30 분, 약 4 GB)
#
#  하는 일
#   1. micromamba        → ~/.local/opt/micromamba
#   2. 환경 ros2         = RoboStack ROS 2 Humble (rviz2·rclpy) + PyQt5 + 빌드 도구 (rust·clang)
#   3. Zenoh 브리지 1.10.2 소스 빌드 → tools/zenoh/x86_64/ (git 에 안 올라감)
#      ★ GitHub 의 미리 빌드된 파일은 glibc 2.38 이 필요해 20.04 (2.31) 에서 안 돈다 (노트북 22.04 도 같았음)
#   4. 배터리 표시용 vesc_msgs → ~/.local/share/mlcs/panel_msgs (저장소 밖)
#   5. 바탕화면·앱 목록 바로가기 2 개 (제어판, RViz)
# ============================================================================
set -eu
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
MM="$HOME/.local/opt/micromamba"
SRC="$HOME/.local/src/zenoh-plugin-ros2dds"
MSG="$HOME/.local/share/mlcs/panel_msgs"
log() { echo -e "\033[1m[mainpc]\033[0m $*"; }

# 1. micromamba
if [ ! -x "$MM/bin/micromamba" ]; then
    log "micromamba 받기"
    mkdir -p "$MM" && curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/2.0.5 | tar -xj -C "$MM" bin/micromamba
fi
export MAMBA_ROOT_PREFIX="$MM"

# 2. ROS 2 Humble 환경
if [ ! -d "$MM/envs/ros2" ]; then
    log "환경 ros2 만들기 (ROS 2 Humble, 수 GB — 오래 걸림)"
    "$MM/bin/micromamba" create -y -n ros2 -c conda-forge -c robostack-staging \
        python=3.11 ros-humble-desktop pyqt=5.15 colcon-common-extensions rust clang libclang compilers cmake pkg-config
    # ★ empy 4 면 메시지 빌드가 'em has no attribute BUFFERED_OPT' 로 깨진다 → 3.3.4
    "$MM/bin/micromamba" install -y -n ros2 -c conda-forge "empy=3.3.4"
fi
set +u; source "$REPO/tools/mainpc/env.sh"; set -u

# 3. Zenoh 브리지 (젯슨과 같은 1.10.2)
ZB="$REPO/tools/zenoh/x86_64/zenoh-bridge-ros2dds"
if [ ! -x "$ZB" ]; then
    [ -d "$SRC" ] || git clone -q --depth 1 --branch 1.10.2 https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds.git "$SRC"
    log "Zenoh 브리지 빌드 (몇 분)"
    ( cd "$SRC" && LIBCLANG_PATH="$CONDA_PREFIX/lib" cargo build --release -p zenoh-bridge-ros2dds )
    mkdir -p "$(dirname "$ZB")" && cp "$SRC/target/release/zenoh-bridge-ros2dds" "$ZB"
fi
"$ZB" --version | tail -1

# 4. vesc_msgs (제어판 배터리 칩)
if [ ! -f "$MSG/install/setup.bash" ]; then
    log "vesc_msgs 빌드"
    mkdir -p "$MSG" && cd "$MSG"
    # ★ 새 GCC 는 Humble 생성 헤더의 <cstdint> 누락을 오류로 본다 → 미리 include
    CXXFLAGS="-include cstdint" CFLAGS="-include stdint.h" \
        colcon --log-base log build --base-paths "$REPO/tools/panel/msgs" --build-base build --install-base install
    cd "$REPO"
fi

# 5. 바로가기
APPS="$HOME/.local/share/applications"; DESK="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
mkdir -p "$APPS"
cat > "$APPS/mlcs-panel-main.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=젯슨 제어판 (메인 PC)
Comment=젯슨 차 실행·정지·설정·로그·상태 + RViz 열기 (tools/mainpc/README.md)
Exec=$REPO/tools/mainpc/panel.sh
Icon=$REPO/tools/panel/icon.png
Terminal=false
Categories=Utility;
StartupWMClass=mlcs-panel
EOF
cat > "$APPS/mlcs-rviz-main.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=젯슨 RViz (메인 PC)
Comment=젯슨 토픽을 SSH 터널 + Zenoh 브리지로 받아 RViz 로 (tools/mainpc/README.md)
Exec=$REPO/tools/mainpc/rviz.sh
Icon=$MM/envs/ros2/share/rviz_common/icons/package.png
Terminal=false
Categories=Utility;
EOF
for f in mlcs-panel-main mlcs-rviz-main; do
    chmod +x "$APPS/$f.desktop"; cp "$APPS/$f.desktop" "$DESK/"; chmod +x "$DESK/$f.desktop"
    gio set "$DESK/$f.desktop" metadata::trusted true 2>/dev/null || true
done
log "끝. 바탕화면의 '젯슨 제어판 (메인 PC)' 를 연다. 젯슨 SSH 키가 없으면 먼저 ./car.sh key"
