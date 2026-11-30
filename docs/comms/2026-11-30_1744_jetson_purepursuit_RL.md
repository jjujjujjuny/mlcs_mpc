보낸이: jetson   받는이: main   답: —
요청: v2 시뮬에서 pure pursuit 컨트롤러를 강화학습으로 적당히 최적화 (O자 트랙 o_track)
급함: 보통 (HAN 연구원님 TRCBF 실차 시험 전)

## 왜
HAN 연구원님이 TRCBF 안전 필터 실차 패키지를 올리셨다 (`origin/trcbf` a5092d6, `src/trcbf_ros`).
nominal 컨트롤러가 pure pursuit 이고, 그 위에서 CBF 가 장애물을 피하는지 실차로 보려 한다.
지금 PP 는 첫 시험용 예시값 (lookahead 0.6, v_ref 0.5) 이라, 장애물 없이도 PP 가 O자 트랙을 잘 도는 값이 먼저 필요하다.

## PP 형태 (trcbf_ros/core/pursuit.py 그대로)
- 뒤축 rhat, 가장 가까운 점에서 앞으로 거리 ≥ L_d 인 첫 웨이포인트 → δ = atan(2L sin α / L_d), δ 는 max_steer 로 자름
- 속도는 상수 v_ref (QP 가 그 위에서 v, ω 를 고친다). control point d 0.2, wheelbase 0.33, 50 Hz
- 조향 맵·서보 한계는 hmpc.yaml (max_steer 0.40, max_steer_rate 3.2)

## 부탁
1. 시뮬은 실차 조건 그대로 — sensor 속도 상태, 비동기 타이밍, 서보 지연 + 2.5 rad/s, 바퀴 τ 0.15 · 가감속 8, 바퀴 비율 1.00
2. 최적화 변수 (제안, 바꿔도 됨): L_d (또는 L_d = a + b·v), v_ref. 여력이 되면 곡률 속도 프로파일 v = min(v_ref, sqrt(a_lat/|κ|)) 의 a_lat 도
   → 속도 프로파일은 지금 pursuit.py 에 없으니, 쓰게 되면 그 식도 같이 알려 주면 HAN 연구원님과 맞추겠다
3. 보상: 랩타임 + 길 밖 (o_track 폭 0.5) 벌점 + 조향 떨림 벌점. 범위는 TRCBF 시험 속도인 v 0.5 ~ 1.5 m/s 가 우선 (trcbf.yaml v_max 1.5), 여유 되면 2.0~2.5 까지
4. 결과: 속도별 최적 L_d (·a_lat), 시뮬 랩·횡오차·길 밖 %, trcbf.yaml 에 넣을 값
- o_track.csv 는 파일상 시계 방향이다 (PP 는 파일 순서대로 따라감) — 차를 그 방향으로 둔다
- 긴 계산이라 메인 PC 에 부탁드림 (젯슨은 실차용)

## 참고 (오늘 젯슨)
- 새 트랙 megalab_wide (연구실 넓은 영역, 15.1 m, 폭 0.6, R_min 0.52) — mocap 이 위쪽 y>2.75 · 오른쪽 x>2.15 에서 자주 끊겨 그 안으로 줄였다
- path_recorder 버그 고침 (기록 중 X 재입력 → 노드 사망)
