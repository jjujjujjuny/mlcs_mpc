# 메인 PC 에서 젯슨 제어판·RViz 쓰기

메인 PC (192.168.1.2, Ubuntu 20.04 + ROS 1 Noetic) 에서 노트북과 같은 제어판과 RViz 로 젯슨 차를 다룬다.
노트북을 켜거나 젯슨에 SSH 로 들어가지 않아도 된다. 2026-12-08 설치.

## 바로 쓰기

바탕화면 아이콘 두 개:

| 아이콘 | 하는 일 |
|---|---|
| **젯슨 제어판 (메인 PC)** | 노트북 `./car.sh panel` 과 같은 창이다. 상태 칩, bench·주행 시작, 정지, race.yaml 설정, 로그·화면 탭, `출발 (B)`, **RViz 열기** 버튼이 있다 |
| **젯슨 RViz (메인 PC)** | 제어판 없이 RViz 만 연다 (노트북 `tools/zenoh/laptop.sh` 와 같다) |

순서:

1. 젯슨을 켜고 같은 공유기에 붙는지 본다. 젯슨 주소는 `tools/zenoh/.car_host` 이고, 지금은 192.168.1.7 이다
2. **젯슨 제어판 (메인 PC)** 을 연다. `SSH ✓` 칩이 초록이 되면 된다
3. 제어판에서 `bench 시작` 또는 `주행 시작` 을 누른다. 젯슨 쪽 Zenoh 브리지는 주행과 같이 자동으로 뜬다
4. 칩이 차례로 채워진다: `토픽 ✓`, 배터리, 위치, 속도, 솔버 p95
5. `RViz 열기` 를 누른다. 맵·스캔·차 위치·MPC 경로가 보인다. Fixed Frame 은 map 이다
6. 끝나면 `정지 (Ctrl+C)` 를 누르고 제어판 창을 닫는다. 창을 닫으면 메인 PC 쪽 브리지·SSH 터널도 같이 내려간다

- 처음 아이콘을 누를 때 Ubuntu 가 "신뢰하지 않는 실행기" 라고 하면, 아이콘을 오른쪽 클릭하고 **실행 허용** 을 누른다
- 터미널에서 띄우려면: `tools/mainpc/panel.sh`, `tools/mainpc/rviz.sh`
- 로그: `/tmp/mlcs_panel_main.log`, `/tmp/mlcs_rviz_main.log`, `/tmp/mlcs_panel_bridge.log`, `/tmp/mlcs_laptop_bridge.log`

## 주의

- **노트북과 동시에 열지 말자.** 상태 보기는 둘 다 돼도 괜찮다. 그런데 주행 시작·정지·설정을 양쪽에서 누르면 서로 덮어쓴다. 한쪽에서만 조작한다
- 정지는 지금처럼 **젯슨에 직결된 조이스틱** 으로 한다 (LB 수동, START 비상 정지). 제어판은 SSH 명령이다. 와이파이·유선이 끊겨도 주행은 계속된다 (tools/panel/README.md 원칙)
- RViz 는 `~/.cache/mlcs/laptop.rviz` 사본을 연다. 화면 배치를 저장소에 남기려면 `cp ~/.cache/mlcs/laptop.rviz tools/zenoh/laptop.rviz` 후 commit 한다 (노트북과 같은 파일이다)
- 젯슨에서 제어판 창을 직접 띄우지는 않는다. GUI 가 젯슨 CPU 를 써서 솔버 시간이 늘 수 있다. 젯슨 앞에서는 터미널 `./race.sh`, `./drive.sh …` 를 쓴다

## 무엇이 어디에 설치됐나 (sudo 없음, ROS 1 은 안 건드림)

| 것 | 위치 | 비고 |
|---|---|---|
| micromamba 2.0.5 | `~/.local/opt/micromamba` | conda 패키지 관리자 (단일 실행 파일) |
| 환경 `ros2` | `~/.local/opt/micromamba/envs/ros2` | RoboStack ROS 2 Humble (rviz2, rclpy), PyQt5 5.15, rust, clang. empy 는 3.3.4 로 고정 |
| Zenoh 브리지 1.10.2 | `tools/zenoh/x86_64/zenoh-bridge-ros2dds` | 소스 빌드 (`~/.local/src/zenoh-plugin-ros2dds`). git 에 안 올라감 (.gitignore) |
| vesc_msgs (배터리 칩) | `~/.local/share/mlcs/panel_msgs` | 저장소 밖에서 colcon 빌드 |
| 바로가기 | `~/Desktop/`, `~/.local/share/applications/` | `mlcs-panel-main.desktop`, `mlcs-rviz-main.desktop` |
| 실행 스크립트 | `tools/mainpc/` | `env.sh` (환경 켜기), `panel.sh`, `rviz.sh`, `setup.sh` |

- `env.sh` 는 ROS 1 변수 (`ROS_MASTER_URI` 등) 를 지우고 Humble 환경을 켠다. ROS 1 터미널과는 섞이지 않는다
- 제어판 코드 (`tools/panel/car_panel.py`) 와 브리지 스크립트 (`tools/zenoh/laptop.sh`, `link.sh`) 는 **노트북과 같은 파일을 그대로** 쓴다. 메인 PC 용으로 고친 젯슨·노트북 파일은 없다
- 연결 경로 (노트북과 같다): 메인 PC 127.0.0.1:17447 ──SSH 터널──▶ 젯슨 127.0.0.1:7447 (젯슨 브리지). 젯슨 브리지는 와이파이에 열려 있지 않고, SSH 키가 있는 PC 만 붙는다

## 다른 PC 에 다시 설치

```bash
cd ~/Desktop/hypermpc/mlcs_mpc && git pull
tools/mainpc/setup.sh        # 20~30 분, 약 4 GB. sudo 필요 없음
./car.sh key                 # 젯슨 SSH 키가 아직 없으면 (한 번, 젯슨 비밀번호 필요)
```

setup.sh 가 하는 일: micromamba → 환경 ros2 → Zenoh 브리지 빌드 → vesc_msgs 빌드 → 바로가기.

설치하다 만난 문제와 대처 (setup.sh 에 들어 있다):

- **GitHub 의 미리 빌드된 브리지는 안 돈다.** glibc 2.38 이 필요한데 20.04 는 2.31 이다. 노트북 22.04 도 같은 문제였다 → 소스 빌드 (약 3.5 분)
- **메시지 빌드가 `em has no attribute BUFFERED_OPT` 로 깨진다.** empy 4 때문이다 → empy 3.3.4
- **메시지 빌드가 `'uint32_t' does not name a type` 으로 깨진다.** 새 GCC 가 Humble 생성 헤더의 `<cstdint>` 누락을 오류로 본다 → `CXXFLAGS="-include cstdint"`

## 확인한 것 (2026-12-08)

- ✓ 메인 PC → 젯슨 SSH (키 등록됨), `remote.sh status` 조회
- ✓ 환경 안에서 rclpy · PyQt5 · vesc_msgs import, rviz2 가 OpenGL 4.6 (RTX 3080) 으로 뜸, laptop.rviz 열림
- ✓ 제어판이 브리지 (link.sh → SSH 터널 → zenoh-bridge-ros2dds) 를 띄움
- **아직 안 함 (젯슨 배터리로 꺼져 있었다): 실제 토픽 수신.** 다음에 젯슨을 켜면 아래를 확인한다
  1. 제어판 칩 `토픽 ✓`, 배터리 %, 위치 좌표, 솔버 p95 가 채워지는가
  2. `RViz 열기` 에서 맵·스캔·차 위치가 보이는가 (mocap 주행이면 트랙·차 위치)
  3. RViz `2D Pose Estimate` 가 젯슨에 도착하는가 (bench 에서)
  4. 메시지가 안 오면 `/tmp/mlcs_laptop_bridge.log`, `/tmp/mlcs_tunnel.log` 를 본다

## 지우기

```bash
rm -rf ~/.local/opt/micromamba ~/.local/src/zenoh-plugin-ros2dds ~/.local/share/mlcs/panel_msgs \
       tools/zenoh/x86_64 ~/Desktop/mlcs-*-main.desktop ~/.local/share/applications/mlcs-*-main.desktop
python3 -m pip uninstall -y PyQt5 PyQt5-sip     # 12-08 처음에 시스템 python 에 넣은 것 (지금은 안 씀)
```
