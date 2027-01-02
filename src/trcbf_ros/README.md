# trcbf_ros: TRCBF 안전 필터 실차 노드

mocap pose 는 정답으로만 쓴다. 노드는 그것을 10 Hz 로 솎고 noise 를 넣은 측정으로 pose EKF 를 돌린 뒤,
EKF 의 $(\hat x, P)$ 로 장애물마다 worst case 를 TRS 로 풀어 QP 제약 한 줄을 만들고 pure pursuit 의
$u_{\mathrm{des}}$ 를 거른다. 이론과 수식은 TRCBF 저장소의 v2 원고와 슬라이드 Part 6 (p.18–27) 에 있다.

이 패키지는 mlcs_mpc (`main`) 를 고치지 않는다. mocap_bridge, safety_node, 조이스틱, 조향 맵·서보 한계
(`config/hmpc.yaml`), 웨이포인트는 mlcs_mpc 의 것을 쓴다.

**`/mpc/state` 기준점**: 11-26 부터 mocap_bridge 는 앞축 중심의 pose 를 보낸다. `mocap.yaml` 의
`ref_point: front` 는 Motive 피벗과 `offset_x/y` 를 앞축 중심에 맞췄다는 약속이고, 이 값 자체는 bridge 에서
옆 속도 계산에만 쓰인다. launch 가 그 값을 노드의 `state_ref` 로 넘기면 (race.sh 가 hmpc 에 하는 것과 같다)
노드는 받자마자 뒤축으로 바꾼다. 뒤축 = 앞축 − wheelbase·(cos ψ, sin ψ), 옆 속도는 −wheelbase·r 만큼 바뀐다.
자전거 모델과 control point ($d$ = 뒤축에서 앞으로 0.175 m, 앞축에서 뒤로 0.155 m = 차체 중심. 12-21 까지 0.2 m) 는 예전처럼 뒤축 기준이다.
기준점을 잘못 읽으면 장애물 거리가 0.33 m 틀리므로 launch 가 다음 경우를 막는다.
- `mocap:=true` (기본) 에서 `state_ref:=` 가 `mocap.yaml` 과 다르면 띄우지 않는다.
- `mocap:=false` (/mpc/state 를 다른 곳에서 낸다) 면 `state_ref:=front|rear` 가 필수다.
- 기준점이 앞축인데 `mocap.yaml` 과 `trcbf.yaml` 의 `wheelbase` 가 다르면 띄우지 않는다.
- launch 없이 노드만 띄우면 `state_ref` 가 비어 정지 상태로 기다린다.

launch 는 mlcs_mpc `track_viz` 에도 같은 `state_ref` 를 넘겨, RViz 의 차체 상자를 뒤축 기준으로 그리게 한다
(mlcs_mpc `83fdb8b`). drive.sh 처럼 `wheel_odom` 도 띄우고 (이미 떠 있으면 건너뜀), `mocap.yaml` 의
`vel_source: sensor` 는 자이로 r 을 거기서 받는다.

## 실차 세션 (날짜별 지시)

새 지시는 이 절의 맨 위에 쌓는다. 항목마다 무엇을 몇 번, 어떤 순서로 돌릴지만 적고, 설정의 뜻은 아래 "설정" 절에 있다.
로그는 지금처럼 `data/runs/runs_<날짜>_trcbf.tar.gz` 로 올린다.

### 2027-01-02 작성 — 실험 3: 큰 원을 경로 쪽으로 10 cm, k_alpha 4, 1.25 m/s (41~64, 24 run), 후보 시험 (65~74, 10 run)

장면 `arc025`: arc015 의 큰 원 (r 0.8) 을 크기는 그대로 두고 경로 쪽으로 10 cm 옮겼다. 중심은 mocap (0.127, 0.278) 이다
(arc015 는 (0.033, 0.246)). 안전 원이 경로를 넘는 깊이가 13 cm 에서 23 cm 가 된다. 콘은 없다.
**1~40 번과 다른 설정: k_alpha 4 (5 아님), v_ref 1.25 (1.5 아님), lookahead 0.91 (= 0.5 + 0.33·v_ref).** 번호를 고르면
제어판과 자동 진행이 이 값을 채운다. 나머지는 1~24 번과 같다: 측정 10 Hz, 기본 noise, 후진 켬, cccbf_eta (z = 2.80), 8 바퀴.
같은 날 먼저 올린 41~64 (커밋 901aa4d: `arc020`, 5 cm, k_alpha 5, v_ref 1.5) 는 이것으로 바꿨다. 커밋 6dbc42f 의 후보 65~76 (`arc030`, `arc020`) 도
아래의 65~70 으로 바꿨다.

| 번호 | noise | seed 마다 순서 |
|---|---|---|
| 41~52 | aniso, seed 1~4 | trcbf → mrcbf → cccbf_eta |
| 53~64 | iso, seed 1~4 | trcbf → mrcbf → cccbf_eta |

**후보 시험 (65~74)**: 원을 r 0.85 로 키우고 경로를 넘는 깊이는 23 cm 그대로 둔 장면 `arc025_r085` 를 seed 1 로 한 번씩 돌려 본다 (72~74 만 seed 2~4).
맞은편 직선에서 안전 원까지가 39 cm 에서 29 cm (arc015 와 같은 값) 로 줄어, 거기서 mrcbf 만 반응하는지 (속도, 경로) 본다. 실험 3 과 따로 센다.
k_alpha 4, v_ref 1.25, lookahead 0.91, margin 끔, 게이트 190 은 41~64 와 같다. 중심은 mocap (0.080, 0.262) 이다.

| 번호 | noise | 순서 |
|---|---|---|
| 65~67 | aniso | trcbf → mrcbf → cccbf_eta |
| 68~70 | iso | trcbf → mrcbf → cccbf_eta |
| 71~74 | iso | cccbf_eta, **후진 끔**, seed 1~4 (나머지는 70 번과 같다). 해 없음으로 끝나도 결과이므로 다시 돌리지 않는다 |

- **시작 전 (젯슨)**: 커밋하지 않은 임시 표가 있으면 먼저 따로 보관한다. 그다음 `git pull && git merge origin/trcbf`,
  `colcon build --symlink-install --packages-select trcbf_ros` (새 장면 파일).
- **★ 젯슨의 표 확인**: 자동 진행은 젯슨의 표로 돈다. 이 표는 74 run 이다 (예전 표는 64, 70, 71, 76 이라 nexp 대조에서 걸린다). 젯슨에서
  `cd tools/panel && python3 -c "import exp_1218 as X; print(X.exp_label(41))"` 이
  `41  실험3 [큰 원 10 cm] arc025 trcbf aniso seed 1 ET ka4 v1.25` 를 내는지 본다. 제어판 노트북도 같은 커밋으로 맞추고 다시 켠다.
- **★ 게이트 출발**: 제어판으로 돌리면 '게이트 출발' 을 켜고 190 을 넣는다 (기본은 꺼짐이고, 꺼진 채로 돌아도 걸러지지 않는다).
- 바닥에 원을 표시했으면 중심을 arc015 자리에서 경로 쪽으로 옮긴다: 41~64 는 10 cm, 65~74 는 5 cm (원은 r 0.85). 배터리는 가득 채운다.
- **run**: 제어판 '자동 진행' 41~64, 또는 `tools/panel/remote.sh auto start 41 64 8 10 gate=190 nexp=74`.
  후보 시험은 65~74 로 따로 돌린다 (64 뒤에 바닥 표시를 바꾼다). 제어판의 끝 번호 기본값은 74 이므로 번호를 확인한다.
- 자동 진행이 도는 동안에는 pull 하지 않는다. 끝난 뒤 젯슨과 노트북을 같은 커밋으로 맞춘다.
- 나온 run 은 모두 센다. QP infeasible 이나 정체로 끝난 run 도 결과이므로 그대로 두고 다음 번호로 넘어간다 (정체면
  진행기가 멈추고 기다린다: `tools/panel/remote.sh auto resume next`). 다시 돌리는 것은 장비 문제 (mocap 끊김,
  조이스틱 개입) 뿐이고, 그때는 첫 시도의 로그도 남기고 이유를 README 에 적는다.
- 세는 것: 중단 (infeasible, 정체), h < 0, 정지·후진 명령이 나온 통과, 원까지의 최소 거리.

### 예전 번호 41~99 (2027-01-01~02 의 시험, 표에서 뺌)

41~64 를 실험 3 에 쓰면서 아래 시험은 표에서 뺐다 (65~74 는 후보 시험에 다시 썼다). 로그의 csv 이름에는 그때의 번호가 남아 있다. **같은 번호라도 장면 이름
(지금은 arc025, arc025_r085) 이 다르면 다른 run 이다.** 1~64 의 정의와 지시는 git 1d33423 에 있다.

| 예전 번호 | 내용 | 로그 |
|---|---|---|
| 41~52 | arc015 에서 하나씩 바꿈: 후진 끔, 측정 5 Hz, noise 1.5 배 | 올리지 않음 |
| 53~60 | arc015, CC-CBF 원래 식 (z 1.64) | 올리지 않음 |
| 61~84 | 큰 원 + 콘 (arc015_cone), aniso 61~72, iso 73~84 | `runs_20270101_trcbf_cone`, `runs_20270102_trcbf_cone_iso` |
| 85~99 | 젯슨의 임시 표로 돈 시험 (다른 장면, 콘 장면의 noise 1.5 배) | 올리지 않음 |

### 2026-12-31 작성 — 실험 1, 2 를 모두 같은 코드로 다시 (40 run)

12-22 까지 MR-CBF 와 CC-CBF 는 cvxpy 를 거쳐 풀어서, 계산이 TRCBF 보다 약 7 ms 늦었다. 이번에는 세 방법이 모두 같은
코드로 Clarabel 을 바로 부르고, 제약식 계산은 세 방법 모두 numba 로 컴파일한다 (`trcbf.yaml` 의 `compiled: true`,
논문 Table III 와 같은 조건).
세 방법의 식은 12-22 와 같다. MR-CBF 는 원 논문대로 가중치 없는 오차 크기 $\Vert e\Vert_2$ 를 쓴다 (`core/mrcbf.py`). 속도, 장면, seed, noise 는 12-22 와 같다.
실험 2 (margin) 도 같은 코드로 다시 돈다. 논문의 모든 실차 결과를 한 코드, 한 날에 얻는다.

| 번호 | noise | seed 마다 순서 |
|---|---|---|
| 1~12 | aniso, seed 1~4, k_alpha 5 | trcbf → mrcbf → cccbf_eta |
| 13~24 | iso, seed 1~4, k_alpha 5 | trcbf → mrcbf → cccbf_eta |
| 25~40 | iso, seed 1~8 (장면 side030), k_alpha 5 | trcbf margin 끔 (M0) → margin 켬 (M1) |

- **run 당 8 바퀴** (12-22 까지 10).
- 실험 1 은 12-31 에 k_alpha 5 로 한 번 (csv 이름 `_ka5`), 저녁에 6 으로 한 번 (`_ka6`) 돌았다. 둘을 섞어 세지 않는다. 01-01 부터 표는 다시 5 다. 그날의 41~43 번 (k_alpha 6 시험 3 run, arc015) 은 실험 3 의 41~43 번과 다른 run 이다.
- 번호의 뜻은 12-22 와 같다. BCBF 는 코드에는 있지만 이번 세션에는 넣지 않는다 (`tools/panel/exp_1218.py` 의 `BCBF = False`).
  제어판을 켜는 노트북과 젯슨이 같은 값이어야 한다. 도는 중에는 바꾸지 않는다.

**시작 전**

1. 젯슨 `~/mlcs_mpc` (`main`) 에 `trcbf` 를 합치고 빌드한다:
   `git pull && git merge origin/trcbf`, 그다음
   `cd ~/f1tenth_ws && colcon build --symlink-install --packages-select trcbf_ros && source install/setup.bash`.
2. 제어판을 켜는 노트북의 `mlcs_mpc` 도 젯슨과 같은 커밋으로 맞추고 제어판을 다시 켠다.
3. numba 를 설치하고 확인한다 (cvxpy 는 이제 쓰지 않는다). numpy 가 1.26.x 그대로인지 꼭 본다:
   `python3 -m pip install --user "numba==0.60.0" "numpy<2"`
   `python3 -c "import numpy, scipy, clarabel, numba; print(numpy.__version__, scipy.__version__, clarabel.__version__, numba.__version__)"`
   `python3 ~/mlcs_mpc/src/trcbf_ros/test/test_core.py compiled clarabel program bcbf every`  (모두 ✓, skipped 는 cvxpy 만)
   numba 가 설치되지 않으면 `trcbf.yaml` 의 `compiled: true` 를 `false` 로 바꾸고 40 run 을 모두 그렇게 돈다. 섞지 않는다.
4. 젯슨에 띄운 다른 프로그램을 모두 끈다: `./drive.sh quiet`.
5. 거치대에서 세 방법을 한 번씩 띄운다: `./drive.sh trcbf bench:=true method:=trcbf` (이어서 `mrcbf`, `cccbf_eta`).
   처음 띄울 때는 컴파일하느라 수십 초 걸릴 수 있다 (다음부터는 저장된 것을 쓴다).
   로그 json 의 `solver` 가 `clarabel …, rows numba 0.60.0, mrcbf euclid 12-31` (세 방법 모두 같다. 마지막이 없으면 옛 코드), `d` 0.175, `r_car` 0.3 인지, csv 의 `solve_ms` 가 20 보다 충분히 작은지 본다.
6. 바닥의 장애물 원 (실험 1 은 arc015, 실험 2 는 side030), 녹화, 배터리는 12-18 절과 같다. 배터리는 가득 채워서 시작한다.

**run**: 제어판 '자동 진행' 1~24 를 돌고, 장애물 표시와 배터리를 바꾼 뒤 25~40 을 돈다. 터미널에서는
`tools/panel/remote.sh auto start 1 24 8 10 gate=190 nexp=74`, 그다음 `… auto start 25 40 8 10 gate=190 nexp=74` (게이트는 12-22 와 같은 값).
QP infeasible 로 멈춘 run 은 결과이므로 그대로 기록하고 다음 번호로 넘어간다. 다시 돌리는 것은 장비 문제 (mocap 끊김, 조이스틱
개입, 정체가 아닌 고장) 뿐이고, 결과를 보고 다시 돌리지 않는다.

**끝나고**: 로그를 `trcbf` 브랜치에 `data/runs/runs_<날짜>_trcbf.tar.gz` 로 올리고, 다시 돌린 run 은 이유와 시각을 적어 둔다.

### 2026-12-22 작성 — 차를 덮는 원을 줄여 12-18 의 40 run 을 다시

바뀐 것은 `config/trcbf.yaml` 의 두 값뿐이다. 속도, $k_\alpha$, 장면, seed, 명령은 12-18 과 같다.
- `d` 0.2 → 0.175: control point 를 차체 중심에 둔다. 12-22 에 다시 잰 차는 뒤 overhang 0.09, 휠베이스 0.32,
  앞 overhang 0.10, 전장 0.51, 폭 0.27 이고, 차체 중심은 앞축 뒤 0.155 m 다. 노드의 뒤축은 앞축 (mocap 기준점)
  에서 `wheelbase` 0.33 뒤라 실제 뒤축보다 1 cm 뒤에 있으므로, 거기서 0.175 m 앞이 차체 중심이다. `wheelbase` 는
  `mocap.yaml` 과 같아야 해서 0.33 그대로 둔다.
- `r_car` 0.32 → 0.30: 그 점에서 네 모서리까지 0.2885 m 이고, 1.15 cm 여유를 둔다. 예전 (`d` 0.2) 에는 뒤 0.9 cm,
  앞 5.3 cm 여유였다.

장애물과 바닥 표시는 그대로다. 그래서 안전 원이 2 cm 작아진다: arc015 는 경로를 13 cm (예전 15 cm), side030 은
12 cm (예전 14 cm) 넘어온다. 12-21 까지의 run 과 섞어 세지 않는다.

**시작 전**: 12-18 절과 같다 (`trcbf` 합치고 빌드, `./drive.sh quiet`, 거치대에서 margin 확인, 사진, 녹화).
거치대 run 의 로그 json 에서 `d` 가 0.175, `r_car` 가 0.3 인지도 확인한다. 아니면 빌드가 옛 설정을 쓰는 것이다.

**run**: 아래 12-18 절의 1~40 번을 같은 명령, 같은 순서로 돌린다. 제어판과 자동 진행기 (`tools/trcbf_auto.py`)
의 번호도 같다. 다시 돌리는 기준과 aniso 1~3 번 뒤 확인도 12-18 절 그대로다.

**끝나고**: 로그를 `trcbf` 브랜치에 `data/runs/runs_<날짜>_trcbf.tar.gz` 로 올리고, 다시 돌린 run 과 이상했던 run 을
시각과 함께 적어 둔다.

### 2026-12-18 작성 — 최종 세션: 방법 비교 (arc015) 와 margin (side030), 40 run

보일 것은 두 가지다.
- 실험 1: TRCBF 는 MR-CBF 보다 장애물에 더 가까이 지나가면서도 안전 원에 들어가지 않는다. 같은 신뢰 타원을 쓰는
  CC-CBF η 는 안전 원에 들어간다.
- 실험 2: margin 을 켜면 측정 update 순간에도 B 가 음수로 떨어지지 않는다. 12-08 에는 4 번 대 0 번이라 약했다.
  같은 설정을 8 run 씩 더 돌려 12-08 run (코드 같음) 과 합친다.

**시작 전**

- 12-07 때처럼 젯슨의 `~/mlcs_mpc` (`main`) 에 `trcbf` 를 합치고 (`git pull && git merge origin/trcbf`) 빌드한다:
  `cd ~/f1tenth_ws && colcon build --symlink-install --packages-select trcbf_ros && source install/setup.bash`.
  trcbf_ros 코드는 12-07 이후 바뀌지 않았다.
- 젯슨에 띄운 다른 프로그램을 모두 끈다: `./drive.sh quiet`.
- 거치대에서 margin 을 확인한다: `./drive.sh trcbf bench:=true margin:=true`. 로그의 `c` 가 측정 사이에 1 → 2 로 오르면 된다.
- 사진 두 장을 찍는다: 차 한 장 (mocap 마커가 보이게), 트랙 전체 한 장.
- 바닥에 장애물 원 (arc015) 을 표시한다: 중심은 mocap 좌표 (0.03, 0.25) m, 반지름 0.8 m.
  반짝이는 재료 (은색 테이프, 호일, 광택지) 는 mocap 이 마커로 잘못 볼 수 있으니 쓰지 않는다.
- 휴대폰을 높이 고정해 장애물 원과 그 옆 경로가 다 보이게 두고, 세션 전체를 녹화한다. 녹화를 시작하면 휴대폰 시계를
  한 번 화면에 비춘다 (로그 시각과 맞추기 위해).

**run 하나**

1. 아래 명령을 하나 친다. 제어판에서 실험 번호 (1~40) 를 고르거나 자동 진행 (`tools/trcbf_auto.py`) 을 써도
   같은 인자로 돈다.
2. 조이스틱 B (또는 다른 터미널에서 `./drive.sh go`) 로 출발한다.
3. 같은 출발점에서 10 바퀴 (1.5 m/s 에서 약 95 s) 를 돈다.
4. 조이스틱으로 세운 뒤 `./drive.sh halt`, launch 터미널에서 Ctrl+C.

QP infeasible 로 멈춰 10 바퀴를 못 채운 run 은 그대로 결과로 기록하고 다음 번호로 넘어간다 (멈춤도 방법끼리 비교하는
결과다). mocap 끊김, 조이스틱 개입, 젯슨 이상처럼 방법과 상관없는 이유로 끊긴 run 만 같은 명령으로 다시 돌린다.
run 마다 launch 를 새로 띄운다 (한 launch 에서 다시 출발하면 seed 가 1 씩 올라간다). `seed` 는 비교하는 쪽들이 같은 noise 를 받도록 맞춘 것이니 바꾸지 않는다.

**실험 1. 방법 비교 (24 run)**

```
# aniso (앞뒤 15 cm, 옆 3 cm)
1   ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=aniso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AT
2   ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=aniso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AM
3   ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=aniso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AC
4   ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=aniso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AT
5   ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=aniso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AM
6   ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=aniso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AC
7   ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=aniso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AT
8   ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=aniso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AM
9   ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=aniso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AC
10  ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=aniso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AT
11  ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=aniso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AM
12  ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=aniso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=AC

# iso (5 cm)
13  ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=iso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IT
14  ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=iso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IM
15  ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=iso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IC
16  ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=iso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IT
17  ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=iso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IM
18  ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=iso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IC
19  ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=iso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IT
20  ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=iso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IM
21  ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=iso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IC
22  ./drive.sh trcbf scenario:=arc015 method:=trcbf noise:=iso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IT
23  ./drive.sh trcbf scenario:=arc015 method:=mrcbf noise:=iso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IM
24  ./drive.sh trcbf scenario:=arc015 method:=cccbf_eta noise:=iso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=IC
```

aniso 1~3 번 뒤 확인: aniso 를 1.5 m/s 로 돌리는 것은 처음이다. 1~3 번 중 하나라도 장애물을 못 지나가고 멈추거나
QP infeasible 로 끝나면, 1~12 번을 모두 `v_ref:=1.0 lookahead:=0.83 k_alpha:=3` 으로 바꿔 처음부터 돌린다.

**실험 2. margin (16 run)**

12-08 B0·B1 과 같은 설정이다. margin 끔과 켬을 번갈아 돌린다.

```
25  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
26  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=1 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
27  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
28  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=2 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
29  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
30  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=3 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
31  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
32  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=4 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
33  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=5 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
34  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=5 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
35  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=6 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
36  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=6 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
37  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=7 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
38  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=7 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
39  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=8 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 tag:=M0
40  ./drive.sh trcbf scenario:=side030 method:=trcbf noise:=iso seed:=8 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=M1
```

margin 켠 run 은 로그 파일 이름에 `_ct` 가 붙는다. 안 붙어 있으면 margin 이 꺼진 채 돈 것이니 다시 돌린다.

**끝나고**

- `~/mlcs_data/trcbf/` 의 로그를 `trcbf` 브랜치에 `data/runs/runs_<날짜>_trcbf.tar.gz` 로 올린다.
- 다시 돌린 run 이나 이상했던 run 은 시각과 함께 적어 둔다.

### 2026-12-07 작성 — margin 켜고 끄기 (TRCBF)

준비: 젯슨의 `~/mlcs_mpc` (`main`) 에 지금까지처럼 `trcbf` 브랜치를 합친다
(`git pull && git merge origin/trcbf`). 그다음
`cd ~/f1tenth_ws && colcon build --symlink-install --packages-select trcbf_ros && source install/setup.bash`.

margin (아래 "설정" 의 margin) 을 켜면 측정 update 순간에도 보장이 생긴다. 실차 맞춤 트윈에서 1.5 m/s 의 update break
(update 직후 robust 값이 음수가 된 횟수) 가 80 run 에서 14 → 0, unsafe 는 둘 다 0 이었고, 대신 장애물과의 거리가
약 2 배였다 (1.0 m/s 18 → 36 cm, 1.5 m/s 10 → 22 cm). 12-03 실차 1.5 m/s side030 에서는 margin 없이 update break 가 7 번 있었다.

| tag | 설정 | 인자 |
|---|---|---|
| A0 | 1.0 m/s, margin 끔 | `v_ref:=1.0 lookahead:=0.83 k_alpha:=3` |
| A1 | 1.0 m/s, margin 켬 | `v_ref:=1.0 lookahead:=0.83 k_alpha:=3 margin:=true` |
| B0 | 1.5 m/s, margin 끔 | `v_ref:=1.5 lookahead:=0.99 k_alpha:=5` |
| B1 | 1.5 m/s, margin 켬 | `v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true` |

장면 `scenario:=side030` 과 `scenario:=arc015` 에서 tag 마다 4 run, 모두 32 run. method 는 기본 (trcbf).

1. 거치대에서 한 번: `./drive.sh trcbf bench:=true margin:=true`. 로그의 `c` 가 측정 사이에 1 → 2 로 오르고 `psi0` 가
   찍히는지, json 의 `c_max` 가 2.0 인지 본다.
2. 장면 하나씩, 같은 속도의 0 과 1 을 번갈아 돌린다 (A0, A1, A0, A1, …). 배터리·젯슨 상태가 시간에 따라 바뀌어도
   두 설정에 고르게 나뉜다.
3. 예) `./drive.sh trcbf scenario:=side030 v_ref:=1.5 lookahead:=0.99 k_alpha:=5 margin:=true tag:=B1`

주의: 제어판은 `v_ref`, `lookahead` 만 넘긴다. `margin:=true` 는 `./drive.sh trcbf` 명령에 직접 붙인다 (제어판에서 띄우면
margin 은 꺼진 채다).

### 2026-12-02 작성 — 실험 후보 4개 × 방법 (12-03 에 실행)

기본 조합 C 에서 속도와 $k_\alpha$ 만 바꾼 4개. 시뮬레이션 (실차 맞춤 트윈, 저속 정지 포함) 에서 장애물이 경로 옆
30·40 cm (`scenario:=side030`, `side040`) 일 때 골랐고, 같은 후보를 `method:=trcbf|mrcbf|cccbf|cccbf_eta` 로 돌려 비교한다.

| 후보 | 인자 |
|---|---|
| 0.75 m/s, $k_\alpha$ 2 | `v_ref:=0.75 lookahead:=0.75 k_alpha:=2` |
| 0.75 m/s, $k_\alpha$ 3 | `v_ref:=0.75 lookahead:=0.75 k_alpha:=3` |
| 1.0 m/s, $k_\alpha$ 3 | `v_ref:=1.0 lookahead:=0.83 k_alpha:=3` |
| 1.5 m/s, $k_\alpha$ 5 | `v_ref:=1.5 lookahead:=1.0 k_alpha:=5` |

예) `./drive.sh trcbf scenario:=side030 method:=cccbf v_ref:=1.0 lookahead:=0.83 k_alpha:=3 tag:=c030`.
1.5 m/s, $k_\alpha$ 5 는 30 cm 장면에서 시뮬레이션 20번 중 4–5번 필터가 멈췄다 (40 cm 는 20번 모두 통과).

## 파일

| 파일 | 내용 |
|---|---|
| `trcbf_ros/trcbf_node.py` | ROS 노드. 정지 조건·run 관리·로그·RViz 마커. 계산은 아래 core 를 부른다 |
| `trcbf_ros/core/controller.py` | 한 주기: EKF 예측 → 측정·갱신 → margin → pure pursuit → 필터 → 조향각. `Config` 가 모든 파라미터 |
| `trcbf_ros/core/model.py` | control point 운동학 $g$, $D_i$, $\dot P$. 상태 (x, y, θ) 와 (x, y, cos θ, sin θ) |
| `trcbf_ros/core/ekf.py` | 측정 생성 (seed 고정 noise, iso/aniso) 과 continuous–discrete EKF |
| `trcbf_ros/core/margin.py` | $\eta_\gamma=\chi^2_{n,\gamma}$ ($n\le4$), CC-CBF 의 $z_\gamma$, Corollary 2 의 $c(t)$ 와 reset reference $\psi$ (scipy 없이) |
| `trcbf_ros/core/filter.py` | 모든 method 의 장애물 행, 입력 집합 (전진·후진 cone, 데드밴드), steering cost weight 를 넣은 QP·SOCP |
| `trcbf_ros/core/mrcbf.py` | MR-CBF baseline 의 행 (장애물마다 second-order cone) |
| `trcbf_ros/core/cccbf.py` | CC-CBF baseline 의 행 (1차 근사 Gaussian chance constraint, 장애물마다 second-order cone) |
| `trcbf_ros/core/conic.py` | 모든 방법이 같이 쓰는 풀이: Clarabel 을 바로 부른다 (12-31, 전에는 `socp.py` 가 cvxpy 를 거쳤다) |
| `trcbf_ros/core/bcbf.py` | BCBF 제약식 (12-31) |
| `trcbf_ros/core/compiled.py` | 네 방법의 제약식을 numba 로 컴파일한 것 (12-31, `compiled: true`) |
| `trcbf_ros/core/scenario.py` | 시나리오 (경로 + 장애물) 읽기, 경로 만들기, 미리보기 |
| `trcbf_ros/core/qp.py` | 2변수 QP 를 정확히 (볼록 다각형 위 사영, 반복 없음) |
| `trcbf_ros/core/pursuit.py` | pure pursuit |
| `trcbf_ros/core/frenet.py` | 경로의 Frenet 좌표 $(s, d)$ ↔ $(x, y)$. 장애물 위치를 경로 기준으로 정한다 |
| `trcbf_ros/core/trs.py` | TRCBF 저장소 `src/trcbf/trs.py` 의 복사본. 여기서 고치지 않는다 |
| `trcbf_ros/core/sim.py` | ROS 없는 폐루프 시뮬 (yaml 설정 그대로, 모든 method, 구동기 지연 선택) |
| `config/trcbf.yaml` | 설정 (실차 값) |
| `config/scenario_<이름>.yaml` | 시나리오 (아래 '시나리오 파일') |
| `launch/trcbf.launch.py` | mocap_bridge + trcbf_node + 조이스틱 (+ safety_node, track_viz, rviz 선택) |
| `test/test_core.py`, `test/test_node_fake.py` | ROS 없이 도는 시험 |

## 실차에서

```bash
# 처음 한 번: ~/mlcs_mpc 를 이 패키지가 있는 커밋으로 받은 뒤, 젯슨 워크스페이스에 링크하고 빌드
# (mlcs_mpc 와 같은 방식)
ln -sfn ~/mlcs_mpc/src/trcbf_ros ~/f1tenth_ws/src/trcbf_ros
cd ~/f1tenth_ws && colcon build --symlink-install --packages-select trcbf_ros && source install/setup.bash

# ① mocap  ② VESC 브링업 — mlcs_mpc README 의 실차 순서 그대로 (각각 다른 터미널)
ros2 launch natnet_ros2 natnet_ros2.launch.py server_address:=<MotivePC> client_address:=<젯슨>
ros2 launch f1tenth_stack bringup_launch.py

# ③ 거치대 위에서 조향만 (속도 0). 조이스틱도 같이 뜬다 (joystick:=false 로 끔)
ros2 launch trcbf_ros trcbf.launch.py bench:=true
./drive.sh go            # /mpc/enabled=true. 조이스틱이 수동 모드면 LB 로 자율 전환

# ④ 주행 (run 마다 로그 하나, noise seed = seed + run 번호)
ros2 launch trcbf_ros trcbf.launch.py method:=trcbf noise:=aniso seed:=0 max_time:=60 tag:=S2

# 비교 방법: method:=ball (TRCBF-ball), method:=mrcbf (MR-CBF), method:=cccbf (CC-CBF), method:=cccbf_eta (CC-CBF, TRCBF 와 같은 여유), method:=bcbf (BCBF)
#   — none 을 뺀 모든 방법이 clarabel 을 쓴다 (아래 설치).
#   모든 방법이 같은 설정 (입력 집합, 데드밴드, k_alpha, gamma) 으로 돈다
ros2 launch trcbf_ros trcbf.launch.py method:=ball tag:=S2

# 장애물을 경로 쪽으로 당긴 시나리오: 모든 장애물의 횡방향 거리 |d| [m] (좌우와 s 는 그대로)
#   0.5 = 기본 (경로가 장애물 원 밖 6 cm), 0.3 = 경로가 원 안으로 0.14 m, 0 = 경로 위 (r_car 0.32 기준. 0.30 이면 2 cm 씩 덜 들어간다)
ros2 launch trcbf_ros trcbf.launch.py obs_lateral:=0.3 tag:=L030

# 시나리오 (경로 + 장애물): config/scenario_<이름>.yaml — side040 (= side1, 경로 옆 0.4 m), side030 (0.3 m), rect_demo (형식 예시)
ros2 launch trcbf_ros trcbf.launch.py scenario:=side030 tag:=S030

# 게이트 출발 (12-19): 출발 뒤 필터·로그 없이 nominal 명령으로 웨이포인트 190 (o_track 맞은편 직선) 까지 달리고,
#   0.9·v_ref 이상으로 지날 때 run 시작 (로그 t = 0, json 'gate'). 느리면 한 바퀴 더, 30 s 안에 못 지나면 정지.
#   launch 는 run 마다 새로 (위 규칙 그대로). 자동 진행: remote.sh auto start N M … gate=190 (trcbf_auto.py --gate 190)
ros2 launch trcbf_ros trcbf.launch.py scenario:=arc015 gate_start:=true gate_idx:=190
```

### 시나리오 파일 (12-02)

시나리오는 `config/scenario_<이름>.yaml` 이다. 이름은 영문 소문자·숫자·밑줄만 쓴다 (제어판이 이 경로와 이름을
확인한다). 옛 형식은 `trcbf.yaml` 위에 덮어쓰는 ROS 파라미터 파일이고 (`scenario_side1.yaml`), 새 형식은 경로와
장애물을 적는다. 필드는 `trcbf_ros/core/scenario.py` 맨 위에 설명했다.

```yaml
name: side030
path: {kind: file, file: o_track.csv}        # 또는 kind: oval (straight, radius) / rect (width, height, corner_radius)
start: {s: 0.0}
obstacles:
  - {shape: circle, size: {r: 0.12}, at: {s: 3.05, d: 0.3}}   # s: 출발점에서 주행 방향으로, d: 주행 방향 왼쪽 +
end: {laps: 1, time_limit: 60}
```

- 장애물 모양은 원과 직사각형이다. 직사각형은 필터에서 원 여러 개로 덮인다. 타원과 움직이는 장애물은 형식에만
  있고, 쓰면 아직 오류를 낸다.
- 코드로 만든 경로 (oval, rect) 는 launch 가 `~/.ros/trcbf_scenarios/<이름>.csv` 로 써서 노드와 track_viz 에 넘긴다.
- 장애물은 직선 구간에 둔다. 곡선 반지름이 최소 회전반경 0.83 m 에 가까운 곳에서는 비켜 갈 조향이 남지 않는다.
- 미리보기는 `python3 -m trcbf_ros.core.scenario side030 /tmp/side030.png` 로 만든다. TRCBF 저장소의 시뮬레이션
  (`twin.py`) 도 같은 파일을 읽는다.

젯슨에 Clarabel 을 설치한다 (12-31 부터 none 을 뺀 모든 방법이 쓴다, cvxpy 는 필요 없다. 12-03 에 이미 설치했다). 젯슨의 numpy 는 1.26.x 로 묶여 있어서
(2.x 면 cv2 와 colcon 이 깨진다) 같이 고정한다.

```bash
python3 -m pip install --user clarabel "numpy<2"
```

노트북 (M4) 에서 12-22 로그의 상태로 잰 한 주기 풀이 시간 중앙값은 BCBF 0.10, TRCBF 0.10, MR-CBF 0.11,
CC-CBF 0.12 ms 다 (전진·후진 cone 과 정지 후보 포함, `compiled: true`). 젯슨에서는 로그의 `solve_ms` 로 확인한다. 제어 주기는 20 ms 다.

## 설정 (`config/trcbf.yaml`)

실행할 때 `이름:=값` 으로 덮어쓸 수 있는 것: `method`, `w_omega`, `reverse`, `gamma`, `v_ref`,
`lookahead`, `k_alpha`, `v_dead`, `qv`, `scenario`, `noise`, `seed`, `obs_lateral`, `max_time`, `tag`,
`margin`, `margin_ref`, `margin_bound`, `meas_rate`,
`state_ref` (비우면 `mocap.yaml` 의 `ref_point`). 나머지는 yaml 을 고친다.

기본값은 조합 C (2026-12-01) 다. $k_\alpha$ 1, 후진, 0.75 m/s, `r_car` 0.32 (12-22 부터 `d` 0.175, `r_car` 0.30), 속도 비례 process noise
$Q(v)$, 속도 데드밴드를 쓴다. 11-30 실차 로그 (바퀴가 명령을 0.2~0.4 s 늦게 따라감) 에 맞춘 트윈에서 고른 값이다
(TRCBF 저장소 Lab Records `car_sim_study` v12). 다른 조합과 끄는 법은 다음과 같다.

| 바꾸려면 | 인자 |
|---|---|
| A (0.5 m/s) | `v_ref:=0.5 lookahead:=0.67` |
| B (0.5 m/s, 후진 끔) | `v_ref:=0.5 lookahead:=0.67 reverse:=false` |
| 데드밴드 끄기 | `v_dead:=0` |
| $Q(v)$ 끄기 (11-30 의 상수 $Q$) | `qv:=false` (`config/qv_off.yaml` 을 덮어쓴다) |

예) `./drive.sh trcbf scenario:=side1 v_dead:=0 qv:=false`. 제어판은 `v_ref`, `lookahead` 를 늘 직접 넘기므로
제어판 값 (기본 0.75 / 0.75) 이 yaml 보다 앞선다.

실차 세션에서 쓰는 속도·$k_\alpha$ 조합은 위 "실차 세션" 의 날짜별 항목에 있다.

CC-CBF 는 두 가지다. 둘 다 같은 `gamma` 를 쓰고, 오차를 덮는 여유만 다르다.

| method | 여유 ($\gamma$ 0.95) | 뜻 |
|---|---|---|
| `cccbf` | $z_\gamma=\Phi^{-1}(\gamma)=1.64$ | CBF 조건 하나가 매 순간 확률 $\gamma$ 로 성립 (원래 정의) |
| `cccbf_eta` | $z=\sqrt{\eta_\gamma}=2.80$ | TRCBF 의 신뢰 타원 반지름과 같은 여유. 두 방법의 차이가 여유 크기 때문인지 가른다 |

### margin (update margin, 12-07)

측정 update 로 추정이 튀면 robust 값 $B$ 가 음수로 떨어질 수 있다. margin 을 켜면 측정 사이에 신뢰 타원을 $c(t)$ 배로
키워, update 직전에 $B(\hat x, c_{\max}P)\ge0$ 이 되게 한다. 그러면 update 직후 $B\ge0$ 이 확률 $1-\varepsilon$ 이상으로
성립한다 (v2 원고 Lemma 2, Corollary 2). TRCBF (`method:=trcbf`) 에만 있다.

| 키 | 기본 | 뜻 |
|---|---|---|
| `margin` | false | true 면 $c$ 가 update 직후 1 에서 다음 update 직전 $c_{\max}$ 까지 선형으로 오른다 |
| `margin_bound` | v7 | $c_{\max}$ 식. v7 = $(\eta_\gamma+\bar\eta)/\eta_\gamma$ = 2.0, v6 = 4.0 (예전 식, 비교용) |
| `margin_ref` | exp | reset reference $\psi$: none · linear · compensated · exp. exp 는 $B\ge0$ 이면 $\psi$ 없음과 같고, update 로 $B<0$ 이 되면 다음 update 까지 0 으로 회복시킨다 |
| `epsilon`, `kappa`, `rho` | 0.05, 1, 1 | update 1회당 위반 확률, Lemma 2 의 $\kappa_k$, $\rho_k$ 상한 (EKF 는 미리 모르므로 1) |

exp 를 기본으로 둔 이유: compensated 는 거리 손해를 없애지만, 경계에 붙어 달리다 update 로 조금 밀리면 한 주기
(0.1 s) 안에 물러나야 해서, 바퀴 지연이 있는 트윈에서 infeasible·unsafe 가 늘었다. 로그 열 `c`, `c_dot`, `psi{j}`,
json 의 `c_max` 로 확인한다.

12-03 실차에서 `cccbf` 는 TRCBF 보다 가까이 지나가는 대신 arc015 1.5 m/s 에서 안전 원에 들어갔다. `cccbf_eta` 는 그 비교용이다.
로그 파일 이름에 method 가 들어가므로 두 CC-CBF run 이 이름으로 구분된다.

| 키 | 값 | 뜻 |
|---|---|---|
| `method` | `trcbf` | none / nominal / trcbf / ball (TRCBF-ball) / mrcbf (MR-CBF) / cccbf (CC-CBF) / cccbf_eta (CC-CBF, $z=\sqrt\eta$) |
| `w_omega` | 0.1 | steering cost weight. QP 비용 $(v-v_d)^2 + w_\omega(\omega-\omega_d)^2$. 1 이면 장애물 앞에서 피하지 않고 서기만 한다 |
| `reverse` | true | 후진 허용. 전진 cone 과 후진 cone 에서 각각 풀고 비용이 작은 쪽을 쓴다. 길이 막힌 장면에 필요했다 |
| `v_rev_max` | 0.5 | 후진 속도 상한 [m/s]. 실제 상한은 min(`v_rev_max`, `v_ref`) |
| `gamma` | 0.95 | confidence level, $\eta_\gamma=\chi^2_{3,\gamma}$ = 7.81 (0.99 면 11.34). 12-01 실차 run 은 0.99 였다 |
| `v_ref`, `lookahead` | 0.75, 0.75 | pure pursuit 속도 [m/s] 와 $L_d$ [m] ($L_d = 0.5 + 0.33\,v_{\rm ref}$) |
| `k_alpha` | 1 | $\alpha(B)=k_\alpha B$. 11-30 실차는 10: obs1 에서 안전 원 안 10~17 cm 까지 들어가 멈췄다 |
| `d` | 0.175 | 노드의 뒤축 (앞축 − `wheelbase`) 에서 control point 까지 [m]. 12-22 실측 차체의 중심 (앞축 뒤 0.155). 12-21 까지 0.2 |
| `r_car` | 0.30 | control point 중심으로 차체를 덮는 원 [m]. 네 모서리까지 0.2885 라 1.15 cm 여유. 12-21 까지 0.32 (`d` 0.2), 11-30 은 0.35 |
| `q_pos`, `q_theta`, `q_pos_v`, `q_theta_v` | 0.0002, 0.0005, 0.008, 0.02 | $Q(v)=\mathrm{diag}(q_{\rm pos},q_{\rm pos},q_\theta)+|v|\,\mathrm{diag}(q_{{\rm pos},v},q_{{\rm pos},v},q_{\theta,v})$. 0.75 m/s 에서 11-30 상수 $Q$ (0.002, 0.005) 의 3.1 배, 서 있으면 0.1 배 |
| `v_dead` | 0.105 | 속도 데드밴드 [m/s]: QP 가 $v=0$ 또는 $|v|\ge v_{\rm dead}$ 만 고른다 (VESC `s_pid_min_erpm` 500 / 4781.5). 0 = 끔 |

`w_omega`, `reverse` 는 TRCBF 저장소의 시뮬 (직선 경로 sweep, 2026-11-26~27) 에서, 나머지는 2026-12-01
실차 맞춤 트윈에서 정했다. `gamma` 는 12-03 에 논문의 다른 실험과 맞춰 0.99 에서 0.95 로 내렸다. 후보 4개를 세 방법으로
시뮬레이션해 보니 TRCBF 는 두 값 모두 안전 원 침범이 없었고 0.95 에서 2–4 cm 더 붙었다. 코드의 `Config` 기본값은 예전 동작 (weight 1, 전진만, γ 0.95, 1 m/s) 그대로 두었다.
시뮬 스크립트가 그 기본값에 기대기 때문이다. 실차와 `core/sim.py` 는 yaml 값을 쓴다.

**후진**: `/drive` 에 음수 속도가 나간다 (연구실 조이스틱의 RB+RT 후진과 같은 경로). 처음에는 거치대
(`bench:=true`) 에서 조향만 보고, 바닥에서는 저속으로 킬스위치를 손에 들고 확인한다.

장애물 위치는 웨이포인트 경로의 Frenet 좌표로 정한다. `obs_s` 는 첫 웨이포인트부터 경로를 따라간 거리,
`obs_d` 는 횡방향 거리이고 + 가 진행 방향 왼쪽이다. 기본값은 예전 mocap 좌표 `obs_x/obs_y` 와 1 mm 안으로 같다.
실제 위치는 run 마다 `.json` 의 `obstacles_xy_rho` (원 여러 개면 `obstacles_ell_rdisc` 도) 에 남는다. 장애물은
가상이라 시나리오를 바꿀 때 파라미터만 바꾸면 되고, 바닥 표시를 쓴다면 그 좌표로 옮긴다.

**출발**: `/mpc/enabled=true` 이고 정지 조건이 하나도 없을 때 새 출발 요청이 run 을 시작한다. 출발 요청은
`/mpc/enabled` false→true (`./drive.sh go`), 조이스틱 LB (수동→자율), `/mpc/go` (조이스틱 B) 셋이다.
정지 조건이 걸려 있는 동안 들어온 요청은 버린다. run 이 끝나면 (mocap 끊김, 수동 전환, `max_time`,
QP infeasible 연속 등) 혼자 다시 출발하지 않는다.

**정지**: `./drive.sh halt` (enabled=false, /drive 0) 나 조이스틱 START 로 세운 뒤 launch 터미널에서 Ctrl+C 를
누른다 (0.3 s 동안 speed=0 을 보내고 내린다). 하드웨어 킬스위치는 늘 손에 든다.
`./drive.sh stop` 은 이 노드를 죽이지 않는다 (mlcs_mpc 노드만 찾는다). 남은 노드는 `/drive` 에 다른 발행자가
있으면 출발하지 않지만, 실험이 끝나면 Ctrl+C 로 내린다. `safety_node` (`safety:=true`) 는 다른 발행자로 치지
않고, 경계를 넘으면 `/mpc/enabled=false` 로 이 노드를 세운다.

**고장 래치**: 타이머 안에서 예외가 나면 speed=0 을 계속 보내며 멈춰 있다.
`/mpc/enabled` false→true 로만 풀린다.

## 로그

`~/mlcs_data/trcbf/<시각>_<method>[_ct]_<noise>_s<seed>[_<tag>].csv` (`_ct` = margin 켬) 와 같은
이름의 `.json` (설정 전체, `state_ref`, git commit, 끝날 때 종료 사유·주기 수·infeasible 수). 주요 열:

| 열 | 뜻 |
|---|---|
| `t`, `stamp` | run 시작 기준 시간, 절대 시각 (rosbag 과 맞출 때) |
| `gt_x, gt_y, gt_th` | 정답 control point pose (mocap, 수신 지연만큼 외삽) |
| `meas, y_*` | 이번 주기에 측정했나, 측정값 (없으면 nan) |
| `xh_*, P_*` | EKF 추정과 공분산 |
| `nees, in_set` | $e^\top P^{-1}e$, $e\in\mathcal E_\gamma$ 여부 (평균이 coverage) |
| `c, c_dot` | margin |
| `psi{j}` | 장애물 j 의 reset reference $\psi_j$ (margin 과 `margin_ref` 를 켰을 때, 아니면 0) |
| `delta_des, ud_*, u_*` | pure pursuit 조향각, 조향 한계 안으로 자른 $u_{\mathrm{des}}$, 걸러진 입력 |
| `delta, steer_cmd, speed_cmd` | 실제 조향각, 서보 명령, 속도 명령 |
| `feasible, n_active, solve_ms` | QP (MR-CBF, CC-CBF 는 SOCP) |
| `cone` | 고른 입력 cone: 1 전진, −1 후진, 2 정지 (데드밴드 `v_dead` > 0 일 때의 u = 0), 0 infeasible |
| `h{j}` | 장애물 j 의 실제 barrier (정답 기준, 음수면 충돌) |
| `B{j}` | robust 값 $B(\hat x, P)$. 모든 method 에서 정의가 같다 |
| `Bc{j}` | filter 가 지킨 값: trcbf 는 $B(\hat x, cP)$, ball 은 ball 값, nominal 은 $h(\hat x)$, none·mrcbf·cccbf·cccbf_eta 는 nan |
| `lam{j}, case{j}` | TRS multiplier, case (0 interior, 1 regular, 2 hard, 3 hard_multi; −1 nominal, −2 mrcbf, −3 cccbf, −4 cccbf_eta) |
| `zh_c, zh_s, P4_*` | 상태를 (x, y, cos θ, sin θ) 로 둘 때만: EKF 의 cos·sin 추정과 4×4 공분산 |

## 실차 전에 (맥/PC, ROS 불필요)

```bash
python3 src/trcbf_ros/test/test_core.py         # 수식·QP·EKF·측정 주기·설정 키·폐루프 smoke
python3 src/trcbf_ros/test/test_node_fake.py    # 노드의 정지/재출발/래치/로그 흐름 (가짜 rclpy)
cd src/trcbf_ros && python3 -m trcbf_ros.core.sim --path ../mlcs_mpc/waypoints/1108_5_track_mocap.csv [--lag] [--noise aniso]
```

`core/sim.py` 는 `config/trcbf.yaml` 을 읽어 모든 method 를 데드밴드까지 같은 설정으로 돌린다 (mrcbf, cccbf, cccbf_eta 는
Clarabel 필요). 상태를 (x, y, cos θ, sin θ) 로 두면 margin $c(t)$, ball, mrcbf 는 건너뛴다.

## 알려진 문제

**구동기 지연** (2026-11-30, 직선 경로, 길이 막힌 장면, 0.5 m/s, 후진 켬, γ 0.99, w_omega 0.1, 장면마다
20 run): 지연이 없으면 TRCBF unsafe 0~1 이고, 바퀴 지연 0.4 s 를 넣으면 unsafe 12~16 이다. 필터가 세우라고
해도 차가 약 $v\tau$ (≈ 20 cm) 더 굴러가기 때문이다. 조향 지연 0.13 s 만 넣으면 안전하지만 통과가 1~10 으로
준다. 지연 처리를 정하기 전까지는 경로를 막지 않는 장면 (기본 배치, `obs_lateral` 0.5) 으로 시작한다.
이 숫자와 `core/sim.py` 의 지연 값 (바퀴 0.4 s, 조향 0.13 s) 은 11-24 스냅샷 기준이다. 11-30 VESC 설정
(speed PID 상향) 뒤 땅 위 바퀴 τ 는 0.15 s 다 (mlcs_mpc `race.yaml`). 아직 반영하지 않았다.
2026-12-01: 11-30 TRCBF 실차 로그로 맞추면 바퀴 τ 는 0.2~0.4 s (중앙값 0.3 s) 다. 기본값 (조합 C) 은 이 값에
맞춘 트윈에서 골랐다.

**infeasible 로 오래 멈춤** (2026-11-30 시뮬, 그때의 yaml 설정 = $k_\alpha$ 10, 기본 배치, 6 run × 25 s): 6 run 중 5 run (지연
켜면 6 run) 에서 infeasible 이 25 주기 이상 이어진다. 노드는 이때 run 을 끝낸다 (`max_infeasible_ticks`).
예전 설정도 4 run 이었다. 멈춰 있는 동안 $\dot P=Q$ 가 $B$ 를 깎고, infeasible 주기에는 조향을
그대로 두므로 조향 변화율 창이 움직이지 않는다. 미해결.

**전진·후진 전환이 잦다** (같은 시뮬, 3 run × 25 s): 속도 부호가 기본 배치에서 24~124 번, 장애물이
경로 위 (`obs_lateral` 0) 면 최대 약 180 번 바뀐다. 시뮬 연구의 알고리즘과 같은 동작이다. 실차에서는
`cone` 열로 확인하고, 거치대에서 먼저 본다.

2026-12-01 기본값 (조합 C) 으로 같은 `core/sim.py` 를 돌리면 위 두 가지가 나오지 않는다: 기본 배치 6 run,
`obs_lateral` 0 3 run (각 25 s, 지연 없음과 0.4 / 0.13 s) 모두 infeasible 주기 0, 속도 부호 전환 0.
대신 데드밴드 + $Q(v)$ 에서는 장애물 앞에 막히면 후진하지 않고 서 있을 수 있다 (트윈에서 시간 초과 360 run
중 19 run; 서 있는 비용이 0.105 m/s 이상 후진보다 작고, 서 있는 동안 $Q(v)$ 가 작아 정지가 계속 feasible).

**예전 설정의 결과** (2026-11-24 시뮬, weight 1·전진만·γ 0.95·1 m/s, 기본 장애물 배치, 10 run × 25 s):

| 설정 | none | nominal | trcbf c=1 | trcbf c(t) |
|---|---|---|---|---|
| iso, 지연 없음: unsafe run / coverage | 9 / 0.94 | 9 / 0.95 | 1 / 0.97 | 0 / 0.99 |
| iso, 지연 0.4 / 0.13 s | 9 / 0.90 | 9 / 0.88 | 5 / 0.75 | 2 / 0.88 |
| infeasible 주기 (지연 없음, 12500 중) | 0 | 1572 | 5845 | 10852 |

- TRCBF 는 안전하지만 자주 멈췄다. 장애물이 진행 방향 앞에 있으면 조향은 $B$ 에 $d$ 배로만
  들어가서 filter 는 사실상 감속만 쓴다. 정지 상태에서도 $\dot P=Q$ 가 $B$ 를 깎아서 QP 가
  infeasible 해진다. `v_min: 0`, `k_alpha: 10` 은 이것을 줄이려는 값이다 (`k_alpha: 1` 이나
  `v_min: 0.2` 면 거의 항상 infeasible). 예전 설정 (weight 1, 전진만) 의 이야기다. 지금 설정 (weight 0.1,
  후진) 에서는 반대로 `k_alpha` 1 이 멈춤도 적고 안전하다 (위 '설정').
- margin $c(t)$ 를 켜면 대부분 멈춰 있었다 (12-07 전, `margin_bound: v6`, $\psi$ 없음). 측정 사이 0.1 s 에 $c$ 가
  1→4 로 오르면서 $B$ 가 $\dot c\,\partial B/\partial c$ 만큼 깎이고, $\alpha(B)=k_\alpha B$ 는 한 주기에
  $e^{-k_\alpha T_s}$ 만큼만 줄게 하므로 $B$ 의 바닥이 한 주기 감소량의 $1/(1-e^{-k_\alpha T_s})$ 배
  ($k_\alpha$ 1, 10 Hz 면 10.5 배) 로 올라간다. 12-07 부터 공저자 v7 원고를 따른다:
  $c_{\max}=(\eta_\gamma+\bar\eta)/\eta_\gamma=2$ (`margin_bound: v7`, Lemma 2 의 두 bound 중 작은 쪽) 이고,
  행은 $B(\hat x,cP)-\psi_j$ 에 건다 (Corollary 2). $\psi_j$ 는 update 마다 $b=B_j(\hat x,P)$ 에서 시작해 다음
  update 까지 0 이상으로 내려간다. `compensated` 는 바닥을 한 주기 감소량 정도로 낮춰 더 붙지만, 그 경계에서
  update 로 조금 밀리면 한 주기 안에 물러나야 해서 지연 있는 차의 트윈에서 infeasible·unsafe 가 늘었다.
  기본 `exp` ($\psi=b\,e^{-k_\alpha s}$, $b<0$ 이면 선형으로 0 까지) 는 $b\ge0$ 일 때 행이 $\psi$ 없음과 같아서
  바닥을 여유로 남기고, update 로 $B<0$ 이 된 뒤의 회복만 더한다. 기본값은 여전히 `margin: false`
  (시뮬레이션 비교: TRCBF 저장소 `experiments/configs/e12_twin.yaml` 의 stage `margin_v7`, `margin_v7_fast`).
- $\varepsilon=0.05$ 는 update 마다의 값이다. 30 s 주행 (300 update) 에서 Corollary 2 의
  $1-\sum_k\varepsilon_k$ 는 의미가 없다.
- 구동기 지연 (바퀴 0.4 s, 조향 0.13 s) 을 넣으면 coverage 가 0.95 아래로 떨어진다. infeasible 로
  멈출 때 EKF 는 u=0 을 믿지만 차는 관성으로 더 간다. `q_pos`, `q_theta` 는 주행 로그의 NEES 로 맞춘다.
- 이론의 보장은 각 시각의 $\mathbb P(x(t)\in\mathcal C)\ge\gamma$ 이다. 경계에 붙어 달리는 동안
  한 번도 위반하지 않을 확률이 아니므로, "unsafe run 비율" 은 0 이 아니어도 된다.
- 12-01 에 젯슨에서 trcbf 로 37 run 을 돌렸다 (`data/runs/runs_20261201_trcbf*.tar.gz`). 12-03 에는 mrcbf·cccbf 와 새 형식
  시나리오를 처음 돌렸다 (`runs_20261203_trcbf.tar.gz`). cccbf_eta 는 아직 실차에서 안 돌렸으니, 처음에는 `bench:=true` 로
  한 번 띄워 본다.
