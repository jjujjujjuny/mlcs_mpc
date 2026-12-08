# 메인 PC (Ubuntu 20.04 + ROS 1) 에서 ROS 2 Humble 사용자 환경 켜기 — source 로 부른다 (다른 스크립트가 부름)
#   micromamba: ~/.local/opt/micromamba, 환경 이름 ros2 (setup.sh 가 만든다)
export MAMBA_ROOT_PREFIX="${MAMBA_ROOT_PREFIX:-$HOME/.local/opt/micromamba}"
# ROS 1 Noetic 이 source 돼 있으면 섞이지 않게 지운다
unset ROS_MASTER_URI ROS_PACKAGE_PATH ROS_ROOT ROS_ETC_DIR CMAKE_PREFIX_PATH PYTHONPATH ROS_DISTRO ROS_VERSION
eval "$("$MAMBA_ROOT_PREFIX/bin/micromamba" shell hook -s bash)"
micromamba activate ros2
export ROS_LOCALHOST_ONLY=1      # 메인 PC 브리지와 RViz·제어판은 이 PC 안에서만 만난다 (노트북과 같음)
# VS Code snap 터미널에서 띄울 때 GTK 경로 섞임 방지 (car.sh unsnap 과 같음)
unset GSETTINGS_SCHEMA_DIR GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR
