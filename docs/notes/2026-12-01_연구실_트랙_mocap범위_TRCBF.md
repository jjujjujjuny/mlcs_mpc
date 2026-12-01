# 2026-11-29 ~ 12-01 연구실 트랙 만들기 · 차 최소 반경 · mocap 범위 재측정 · TRCBF 실차

## 현재 상태 요약 (2026-12-01 16:30 기준)

11-26 노트 이후 연구실 mocap 영역에 맞는 자작 트랙을 만들고 (megalab → megalab_wide → lab1201), HyperMPC 를 v_max 5.9 까지
교착 없이 돌렸다. 그 과정에서 **차의 실제 최소 회전 반경이 ≈ 0.8 m (속도 무관)** 라는 것과 **트랙 곡률이 그보다 급하면 MPC 가
감속해도 못 돈다**는 것을 확인했다. mocap 범위를 수동 주행으로 다시 재서 트랙 도구 기본 경계로 바꿨다. HAN 연구원님
TRCBF (pure pursuit + CBF 안전 필터) 를 실차에 올려 제어판에서 돌릴 수 있게 했고, 11-30 설정의 '장애물 옆 정지' 가
12-01 조합 C 에서 사라졌다.

| 항목 | 결과 |
|---|---|
| 바퀴 응답 | VESC 새 설정 (11-30) 땅 위 τ **0.15** (전 0.40), 감속 한계 ws_dec_max 6.0. 메인 PC: v ≤ 3.0 시뮬 트윈 성립 |
| 차 최소 반경 | 조향 최대 (0.40) 에서 **≈ 0.8 m**, 속도 거의 무관 — hmpc 모델 0.83~0.92, 실측 0.74~0.95 일치 |
| 트랙 | megalab_wide (flat 1.0, 14.5 m, R ≥ 1.0) v_max 3~5.9 status·교착 0, 랩 5.6~5.9 s / lab1201 (12-01) 최고 5.82 s |
| MPC 표 | 저자 전처리 없이 설계 곡선에서 바로 (`tools/flatten_track.py --prep`) — 전처리가 곡률을 바꿔서 (R 1.17 → 0.93) |
| mocap 범위 | 12-01 수동 주행 260 s 로 재측정 → `lab_map/data/boundary/mocap_20261201.json` (21.9 m², 꼭짓점 31) = 트랙 도구 기본 경계 |
| TRCBF | 11-30 설정 (k_alpha 10): 장애물 옆 QP infeasible 정지. 12-01 조합 C (k_alpha 1, Q(v), 데드밴드): feasible 100 %, 여러 번 통과 |
| 데이터 | `data/runs/runs_20261130_lab1~3`, `runs_20261201_lab1` (main), `runs_20261130_trcbf`, `runs_20261201_trcbf` (trcbf 브랜치) |

**다음 / 안 풀린 것**

1. lab1201 을 v_max 단계별로 (오늘 16:19 한 번만) — 첫 U턴이 새 경계 오목한 곳으로 0.27 m 나간 효과·mocap 끊김 확인
2. 첫 U턴을 더 깊이 넣으려면 그 구간 반경 0.9 m (차 한계 0.8 에 빠듯) — 실차 한계 원 돌기 (조향 최대 정상 원) 로 먼저 잴 것
3. 곡률 속도 상한 (`corner_alat`) 은 땜질이라 꺼 둠. R < 0.8 코너는 트랙에서 없애는 게 답
4. TRCBF: 조합 C 를 메인 PC 시뮬과 맞대기 (PP 횡오차는 11-30 에 이미 시뮬과 일치), 길이 막힌 장면 (obs1) 은 정면 교착이라 보류
5. mocap 경계의 초록 구간 (가구 때문에 거기까지만 감) 은 가구를 치우면 더 넓을 수 있다

## 1. 바퀴 τ 0.15 와 메인 PC 트윈 (11-30 오후)

- VESC speed PID 를 올린 뒤 땅 위 actuator_id: τ 0.15 (전 0.40), 감속 중앙 −4.3 · p10 −9.0 → `wheel_speed_tau 0.15`, `ws_dec_max 6.0`.
- O자 트랙 τ 0.15 주행 (v 2.5~5.9) 을 메인 PC 가 시뮬과 맞댐: **v ≤ 3.0 은 트윈 성립**, v 4.0·5.9 는 길 밖 38~45 % — O자 v_max 3.0 이하 권장.

## 2. 연구실 트랙 만들기 — megalab → megalab_wide → lab1201

### 2.1 경로 기록 → 트랙 (11-29 ~ 11-30)
- `./drive.sh pathrec` (제어판 '경로 기록 주행'): 조이스틱 X 시작 / Y 정지. 첫 기록이 X 가 안 먹어 날아가서 **세션 전체 자동 기록** (`path_<시각>_all.csv`) 과
  버튼 로그를 넣었고, 기록 중 X 를 또 누르면 rclpy 가 `Logger severity cannot be changed` 로 노드를 죽이던 것 (2.5 분 유실) 을 고쳤다.
- 손 주행은 2 cm 진폭·0.5 m 파장 흔들림이 있어 곡률이 R 0.35 처럼 보인다 → 푸리에 저역 (`tools/smooth_lap_fourier.py`) 로 다듬고 `track_from_lap`.
- megalab (16.8 m, S자·갈고리) → megalab_wide (길 폭 0.7) → mocap 끊김 (위 y > 2.75, 오른쪽 x > 2.15, 정지 46 번) 으로 squash 매핑으로 줄임 (15.1 m, 폭 0.6).

### 2.2 S자에서 교착 — 차 최소 반경 0.8 m (11-30 저녁)
- 19:00~19:20: S자 (s 8.3~10.3, R 0.60~0.65) 에서 status 4 · 교착 후진이 반복.
- 가상 벽이 빡빡했던 것 (경계 ±0.15~0.20) 부터 지점별 `w_left/w_right` 로 넓혔지만 (54b3add) 그대로. 곡률 속도 상한 `corner_alat` 을 넣어 봤지만 (477514c) 땜질.
- **원인**: hmpc 모델을 조향 최대로 일정 주행시키면 R 0.83 (v 0.8~1.5) ~ 0.92 (v 1.8), 실측도 0.74~0.95 — 차가 원래 R ≈ 0.8 보다 작게 못 돈다.
  R 0.6 코너는 모델 안에서 어떤 속도로도 못 도니 MPC 가 감속할 이유가 없고 진도를 택해 벽을 넘는다 → 해가 없어 status 4.
  (60 스텝 = 2 s 예측은 코너를 다 본다. 예측이 짧은 게 아니라 문제가 못 푸는 문제였다.)
- 해결: 트랙을 |κ| ≤ 1.0 으로 편다 (`tools/flatten_track.py`: K=12 푸리에, 원래 모양 최소 변경 + 곡률·경계 벌점).
  사용자 선택으로 flat 1.0 판 (0353b40, 14.51 m, R 1.00).
- **저자 전처리 없이 MPC 표**: 저자 TrackReader (splprep s=2.0, 20 cm) 가 곡률을 바꿔 (설계 R 1.17 → 0.93) `--prep` 로 설계 곡선에서 s·heading·κ 를
  해석적으로 5 cm 간격으로 쓴다 (곡률 = heading 차분 0.002 안). ★ `preptrack` 을 다시 돌리면 덮어써진다.

### 2.3 megalab_wide 결과 (11-30 19:38~19:45)

| 시각 | v_max | 랩 [s] | 비고 |
|---|---|---|---|
| 19:38 | 3.0 + corner_alat 2.0 | 7.36 | 곡률 감속 켬 |
| 19:39 | 3.0 | 5.74~6.25 (7) | |
| 19:41 | 4.0 | 5.74~5.92 (5) | |
| 19:43 | 5.0 | **5.65**~6.07 (10) | 시각화 `docs/notes/figs/20261130_megalab_wide/` |
| 19:45 | 5.9 | 5.63~5.88 (4) | |

- 전 주행 status ≠ 0 · 교착 · mocap 끊김 0, solve p95 22 ms. v_max 3 넘어서는 랩이 안 줄어든다 — 위쪽 U턴 (R 1.0) 을 v_max 와 상관없이 1.85 m/s, 조향 0.40~0.42 최대.
- `tools/run_viz.py`: 트랙·궤적 (속도 색·랩타임·s 에 따른 속도/횡오차)·주행 gif. mocap 한 프레임 튐 (> 0.1 m) 은 그림에서만 메움.

![megalab_wide 궤적](figs/20261130_megalab_wide/trajectory.png)

### 2.4 lab1201 (12-01)
- 새 mocap 경계의 (3, 0) 쪽 오목한 곳까지 쓰도록 첫 U턴 (직선 → 좌회전 → 첫 U턴) 을 끌어당김:
  `flatten_track.py 1.0 --from megalab_wide --margin 0.12 --pull 2.8 -0.55 3.3 6.6 1.0 0.20 --straight 12.6 0.6 0.08 --prep lab1201`.
  `--pull` (구간을 점 쪽으로, 구간별 곡률·경계 여유), `--straight` (구간 곡률 한계) 를 새로 넣었다.
- U턴 끝 x 1.98 → **2.26** (+0.27), 14.74 m, R 0.99, 왼쪽 직선 곡률 ±0.08 안 (전엔 직선 중간 κ −0.95 꺾임).
- **더 못 들어가는 이유**: 오목한 곳은 입구 ≈ 2 m (여유 빼면 1.5) · 깊이 ≈ 1 m. R 1.0 U턴은 입구 1.5 m 를 지나며 ≈ 0.34 m 만 들어간다.
  위쪽 U턴 반경을 키워도 (B 안) 첫 U턴 깊이는 같았다.
- 16:19 첫 주행 (v_max 5.9): 6 랩, 최고 5.82 s, status·교착 0.

## 3. mocap 범위 재측정 (12-01)

- 기존 경계 (`map_boundary_data.json`, 19각형) 가 실제와 달라서, `pathrec` 으로 갈 수 있는 곳을 구석구석 260 s 주행.
  pathrec 에 100 Hz 주행 로그 (data_logger, tag pathrec) 와 mocap_bridge 로그 사본 (`logs/<시각>_mocapbridge.log`) 을 붙였다.
- `tools/mocap_coverage.py`: 끊김 = 바퀴는 도는데 pose 가 그대로인 행 + bridge '불량~복구'. 잘 잡힌 점 (73 %) → 5 cm 격자, 0.25 m 메움, 구멍 채움
  → 윤곽 → 둘레 가우시안 σ 0.25 + Douglas–Peucker 0.06 (꼭짓점 587 → 31, 격자 영역 밖으로 최대 0.11 m).
- 끊기기 직전 점 22 개 0.35 m 안 경계 = **mocap 한계 (58 %)**: 위 (y ≈ 2.8~3.0), 왼쪽 위 모서리, 오른쪽 (x 2.6~3.1), 오른쪽 아래·아래.
  나머지 (왼쪽 가운데, 오른쪽 위 대각선) 는 가구 때문에 거기까지만 간 곳. 다시 잡힌 점은 Motive 재추적이 늦어 늘 안쪽이라 경계에 안 쓴다.
- `draw_track.BOUNDARY` (draw_track·track_from_lap·make_o/s_track·preview 기본값) 와 flatten_track·run_viz 를 이 경계로. 시험은 예전 19각형에 고정.

![mocap 범위](../../lab_map/data/boundary/mocap_20261201.png)

## 4. TRCBF 실차 (11-30 ~ 12-01)

- HAN 연구원님 `src/trcbf_ros` (mocap 정답 → 잡음 측정 10 Hz → EKF → pure pursuit → TRS/QP 필터) 를 main 에 머지하고 젯슨 빌드.
  `./drive.sh trcbf` (natnet·브링업·zenoh 브리지 + trcbf.launch), 제어판 'TRCBF' 칸 (method·v_ref·lookahead·장애물 시나리오, 12-01 은 조합·k_alpha 등).
- 실차에 올리며 고친 것: o_track.csv 가 설치 폴더에 없어 재빌드, 조이스틱 B = /mpc/enabled 겸함 (hmpc 와 같게), launch `lookahead`·`scenario` 인자,
  RViz 에 트랙 선·차·/trcbf/markers. ★ 이후 trcbf 브랜치·`src/trcbf_ros` 커밋은 사용자 허락 뒤에만.
- **PP (장애물 없는 구간)**: v 1.5 L 0.99 횡오차 평균 −4.5 · rms 6.9 · 최대 12.8 cm — 메인 PC v2 시뮬 (−3.9 / 6.7 / 13.6) 과 일치.
  lookahead = 0.5 + 0.33·v (메인 PC 격자 최적화, v 0.5~1.5).
- **11-30 설정 (k_alpha 10)**: 경로 위 장애물 (obs1) 은 조향 없이 감속만 → 정면 교착, 지움. 경로 옆 0.4 m (side1) 도 5 번 중 3 번 장애물 옆 정지.
  원인: α(B) = 10·B 라 B 가 0.03 일 때야 개입 → 바퀴 τ 0.15·조향 지연으로 안전선 안 4 cm → B < 0 이면 어떤 입력도 못 맞춰 QP infeasible, Ṗ = Q 가 B 를 더 깎음.
  지연 없는 시뮬은 v 1.0 3/3 통과, 지연 넣으면 절반.
- **12-01 조합 C (k_alpha 1, Q(v), 데드밴드 0.105, r_car 0.32)**: side1 feasible 100 %, 장애물 최소거리 0.65~0.99 (안전선 0.44), 끝은 수동 전환.
  k_alpha 3 / 5 (v 1.5) 는 3 / 5 번 통과, 0.53 / 0.57 로 더 붙어 빠르게. 11-30 설정을 다시 돌리면 (15:54) 장애물 옆 infeasible 재현.
  표 전체: trcbf 브랜치 `data/runs/runs_20261201_trcbf.tar.gz` 의 README.

## 5. 그 밖에

- 제어판: TRCBF 칸, 아이콘 (`./car.sh panel-icon [그림]`, 기본 광택 빨간 차), 장애물 시나리오 선택.
- track_viz 가 /mpc/state (앞축) 를 뒤축으로 옮겨 차를 그린다 (a841c42).
- race.yaml (젯슨만, 커밋 안 함): track lab1201, v_max 5.9, corner_alat 0.
