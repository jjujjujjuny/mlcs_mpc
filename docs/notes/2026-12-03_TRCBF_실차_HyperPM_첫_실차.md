# 2026-12-03 TRCBF 실차 시험 (mrcbf · cccbf · cccbf_eta) · HyperPM 첫 실차 비교 · megalab_wide2

12-01 노트 ([2026-12-01_연구실_트랙_mocap범위_TRCBF.md](2026-12-01_연구실_트랙_mocap범위_TRCBF.md)) 에 이어진다.
HyperPM vs 상수 비교의 자세한 표·그림은 [2026-12-03_HyperPM_vs_상수_실차.md](2026-12-03_HyperPM_vs_상수_실차.md).

## 현재 상태 요약 (2026-12-03 21:00 기준)

| 항목 | 결과 |
|---|---|
| 역할 분담 | TRCBF 분석은 HAN 연구원님 담당 — 우리는 연구원님이 올린 설정대로 **실차 로그만 쌓아 trcbf 브랜치에 올린다**. 우리 과제 = HyperPM vs 상수 MPC (학부연구 최종보고서) |
| TRCBF 12-03 낮 | 33 run (side040·side030·arc015, trcbf·mrcbf·cccbf, γ 0.95, noise iso/aniso, 후보 4개). side040/030 침범 0. arc015 cccbf v1.5 에서만 안전원 최대 3.9 cm 침범 (2회) |
| cccbf_eta (저녁) | 연구원님 새 method (여유 z = √η = 2.80, cccbf 1.64). 8 run, 1.5 m/s·k5 에서 2 번 안전선 침범 뒤 QP infeasible 정지 (side040 4 cm, arc015 21 cm) |
| HyperPM | 실주행에서 워커가 첫 응답에 죽던 버그 수정 → **오늘이 HyperPM 첫 실제 실차 데이터**. 저속 발산 막으려 hyper_v_min 1.0, hyper_blend 0.5 |
| HyperPM vs 상수 | megalab_wide2 v3.0~5.9. 최고 랩 HyperPM 4.92 s (상수 5.03), 평균은 ±0.07 s 안. HyperPM 은 첫 코너 바깥으로 32~39 cm 벌어지고 솔버 고장 5 회 (상수 0) |
| 트랙 | megalab_wide2 (mocap 약한 아래쪽 0.21 m 안쪽으로, 그 구간 바깥 벽 0.30). 마지막 3 run 은 lab1201 |
| 데이터 | trcbf 브랜치: `runs_20261203_trcbf` (a02c574), `runs_20261203_trcbf2` (3eacffb). main: `runs_20261203_hpm` (3651458), GIF (5f184c2) |

## 1. 환경·도구

- HAN 연구원님 코드 pull (cccbf, scenario.py, side040/side030/arc015/rect_demo, γ 0.95, v_dead, qv) → main 7bae987 에 병합.
- 제어판 TRCBF 칸: method 7 개 (trcbf · mrcbf · cccbf · cccbf_eta · ball · nominal · none), 시나리오 목록은 젯슨에서 읽음,
  후보 조합 (C, A, B, P1~P4 = 0.75/k2 · 0.75/k3 · 1.0/k3 · 1.5/k5, 1130), γ, noise. 로그 태그에 옵션이 붙음.
- 주행 시작 때 VS Code·Chrome 자동 종료는 켜기/끄기로 바꾸고 **꺼 둠** (`~/.mlcs_auto_quiet` 있을 때만 동작).
- cvxpy 설치 (mrcbf/cccbf SOCP 용). 같이 numpy 1.21.5 → 1.26.4, scipy 1.8 → 1.15.3 (`~/.local`). 기존 시험 모두 통과.
- 제어판 **'모델' 선택** (상수 MPC / config/hyper/*.npz) — race.yaml hyper_model 만 바꿈 (3ae71e3). 모델·v_max 바꾸면 기록 태그 자동 제안 (hpm_v30 / con_v30).
- **워커 로그를 주행마다 따로**: `~/mlcs_data/logs/<시각>_<태그>_worker.log` ↔ `drive_<같은 시각>_<태그>.csv`, 헤더에 모델·v_max·트랙 (98b6248).
- 일 나누기: 젯슨 총괄 세션 + 트랙/MPC · TRCBF · 패널 세션, 메인 PC·노트북은 Remote Control 로 직접 메시지.

## 2. TRCBF 실차 (낮, 33 run)

- side040 / side030: 장애물 안전선 침범 0. side030 1.5 m/s·k5 는 175 s 동안 20 번 통과, feasible 100 %.
  k_alpha 7·6 까지 올려도 최소 거리 0.48 m, feasible 97~99 %.
- 방법별: mrcbf 가 가장 넓게 비키고 cccbf 가 가장 바짝 붙는다. 실차 solve p95: mrcbf/cccbf 13~16 ms, trcbf ≈ 5 ms (제어 주기 20 ms 안).
- arc015: trcbf·mrcbf 는 안전 경계를 타지 않음. cccbf v1.0 은 0.69 m 동안 경계를 탔고, cccbf v1.5 는 최대 3.9 cm 두 번 침범.
- 기록된 gt_x/gt_y 는 이미 제어점 (뒷바퀴 축 + d 0.2) 이다 — 다시 d 를 더해 '침범' 을 계산하면 틀린다.

## 3. cccbf_eta (저녁, 8 run, 20:06~20:17)

cccbf 와 같은 SOCP 행인데 여유만 √η 로 키운 비교용. 먼저 거치대에서 한 번 띄워 조향·solve 확인 후 주행.

| 시나리오 | v/k_alpha | 최소거리/안전선 m | 끝 |
|---|---|---|---|
| side040 | 0.75/2 | 0.63/0.44 | 수동 |
| side040 | 1.0/3 | 0.60/0.44 | 수동 |
| side040 | 1.5/5 (1) | **0.40**/0.44 | QP infeasible 정지 |
| side040 | 1.5/5 (2) | 0.50/0.44 | 수동 |
| arc015 | 0.75/2 | 1.24/1.12 | 수동 |
| arc015 | 1.0/3 | 1.22/1.12 | 수동 |
| arc015 | 1.5/5 (1) | **0.91**/1.12 | QP infeasible 정지 |
| arc015 | 1.5/5 (2) | 1.13/1.12 | 수동 |

solve p95 15.6~23.3 ms. 같은 칸 cccbf 재주행은 이번에 없음. 해석은 연구원님께.

## 4. megalab_wide2

- 12-01 mocap 끊김 7 번이 모두 아래쪽 s 0.8~2.2, 중심선보다 **바깥 0.19~0.37 m** — 빠를 때 밀려나가는 자리.
- `flatten_track.py 1.0 --from …/prep_megalab_wide.csv --margin 0.06 --pull -0.37 -2.21 0.3 3.1 1.0 0.35 --wright-max 0.3 3.0 0.30 --prep megalab_wide2`
  → 길이 14.25 m, R_min 1.00, 그 구간 0.215 m 안쪽, 다른 구간 ≤ 2 cm. `--wright-max/--wleft-max` 옵션 새로 (bcb15b5).
- 그래도 HyperPM 고속에서는 같은 자리 바깥으로 벗어나 mocap 이 끊겼다 (§5). 상수는 끊김 0.

## 5. HyperPM 첫 실차와 상수 비교 (20:23~20:48)

- 모델: Jp_lobby (메인 PC 재학습 결과, 1 s 예측 오차 상수 대비 −46 %, 같은 데이터로 다시 맞춘 상수 M_const 는 −14 % 뿐 → 시변 효과). 고속 목표면 M_1203 권장.
- 고친 것: ① ocp_worker 에서 HyperPM 비율 변수 a 가 명령줄 인자 a 를 덮어써 첫 응답에서 워커가 죽음 — **이전 HyperPM 실차 로그는 사실상 HyperPM 이 안 돈 것**.
  ② 출발 (vx 0.25) 에서 네트워크가 앞 Bx ×8.2 등을 내 solve 가 안 돌아옴 → 1.0 m/s 아래 상수, 1.0~1.5 섞음.
- 결과 (wide2 최고/평균 s):

| v_max | HyperPM | 상수 |
|---|---|---|
| 3.0 | **5.23** / 5.34 | 5.33 / 5.41 |
| 4.0 | 5.18 / 5.28 | **5.10** / 5.24 |
| 5.0 | **5.02** / 5.17 | 5.09 / 5.19 |
| 5.9 | **4.92** / 5.11 | 5.03 / 5.13 |

- HyperPM 은 직선·코너 탈출이 빠르지만 (4.85 vs 4.5 m/s) 첫 코너 바깥으로 벌어지고 (벽 침범 32~39 cm vs 13~25), 그때 mocap 범위를 나간다. 끊긴 랩을 빼서 HyperPM 고속 평균은 실제보다 좋게 나왔을 수 있다.
- 솔버 고장 HyperPM 5 회 / 상수 0, status≠0 7 / 0. 추론 1.4~1.6 ms, HyperPM 쓴 비율 0.89~0.99.
- ★ 기록 태그를 매번 안 바꿔 파일 이름 ≠ 실제 조건 (3 run). 워커 로그 헤더 기준으로 매핑 (`tools/compare_runs.py` RUNS 표, 로그와 다르면 멈춤).
- GIF: `docs/notes/figs/20261203_gif/` (v5.9 HyperPM vs 상수 동시 출발, 최고 랩, 가장 깨끗한 v3.0 랩, lab1201). 도구 `tools/race_gif.py`.

## 다음 / 안 풀린 것

1. 보고서: 조건당 run 1 개라 랩 차이는 '경향' 으로만. 시간 되면 v 5.0·5.9 를 한 번씩 더 (같은 배터리).
2. HyperPM 이 첫 코너 바깥으로 벌어지는 이유 — 메인 PC 에 실차 로그로 Jp_lobby vs 상수 예측 오차 재평가와 '파라미터가 튀는 상태' 확인 부탁함 (docs/comms/2026-12-03_2057_jetson_HyperPM_실차_비교.md).
3. M_1203 (v ≥ 3 권장) 실차는 아직 안 함.
4. 주행 전 기록 태그 확인 습관 — 또는 태그를 모델·v_max 에서 자동으로 만들게.
5. TRCBF: 연구원님 다음 지시 대기 (같은 칸 cccbf 짝 비교는 못 함).
6. race.yaml (커밋 안 함) 지금: track **lab1201** (마지막 주행), v_max 5.9, hyper_model Jp_lobby, hyper_v_min 1.0 / blend 0.5. 다음에 상수부터 시작하면 모델 칸 확인.
