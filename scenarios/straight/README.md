# 직선·경사 주행 (straight) — 38개 (12-07 최종 v7; v6 32개, v5 44개, v3 29개)

설정: `configs/straight_v33_v7.csv`(12-07 최종: 앞차 급정거 정리, 아래 "v6 / v7" 절) · `straight_v33_v5.csv`(v3 29개 + G*c D2 12개 + J54b 3개 = 44개) · v4는 J54b 전 41개 · `configs/straight_v33_v3.csv`(12-02: G2 7개와 D4 6개 제외, LOOP는 301 구간 주차 없음. v2는 기록용) · 그림: `figs/overview_straight.png`, 구간별 `figs/<id>.png`
생성: `harness/build_general_v33.py` · overview: `harness/draw_overview_straight.py`

![overview](figs/overview_straight.png)

## 구간

G0(302 −25 % 내리막), G4(J54 곡선), G5, G6, G7, G8(ICEE +19 % 오르막), 그리고 LOOP(한 바퀴 1.95 km).
G2(301 내리막)는 12-02 공식 세트에서 제외(301 앞 노면 상태). LOOP는 그대로 두되 301 구간(loop s 195–375)에는
주차 차량을 두지 않아 아무 상황 없이 지나간다(`parked/LOOP_no301.csv`).
모든 구간 왼쪽에 추월할 차선(반대 방향 주행 차선 또는 실제로는 반대 방향 차선인 Shoulder)이 있다.

## 변형

| variant | 내용 | 대상 |
|---|---|---|
| base | 주차 차량만 | 전 구간 + LOOP |
| D1 | 대향차가 중앙선을 0.3 / 0.5 m 넘어서 옴(6 m/s, 경로만 따라감) | 양방향 구간 G0, G4 |
| D2 | 선행차가 2 / 4 m/s²로 급정거 → 3 s 정지 → 재출발 | G0–G8 |
| D3 | 선행차가 2 m/s²로 서서 120 s 정지(추월해야 함) | G0–G8 |
| ~~D4~~ | 선행차가 5 km/h로 계속 감 — **12-02 제외** | (v2: G0–G8) |

## 판정 (general 모드)

T_max 실패가 없다. OFFROAD / ROUTE는 기록만 하고 에피소드를 끝내지 않으며, 판정선 통과(SUCCESS), 충돌, 길이 비었는데
20 s 정지(STALL), max(300 s, 3 × T_max) 초과(TIMEOUT_CAP)로 끝난다. T_max를 넘겨 통과하면 SUCCESS지만 "late"로 표시된다.

## + 시나리오 (12-05, 공식 세트 밖)

`G{0,4,5,6,7,8}c`: D2(앞차 2 / 4 m/s² 급정거)를 주차 차량 없이 한 것. 설정 `configs/straight_plus_v1.csv`(12개),
생성 `harness/build_plus_v1.py`. PlanT PPO 학습에 없던 경우라 v2 통계에 넣지 않고 따로 보고했다. **12-07부터 공식(`straight_v33_v4.csv`)에 포함.**
같은 날 G0·G4–G8 그림 제목을 v3 config의 변형으로 다시 그렸다(D4 삭제, YAML은 그대로).

## J54b: J54 평지 앞차 비상 정지 (12-07, 공식, TTC 시험)

- 사용자 요청(12-07): 오르막이 아닌 평지에서, 앞차 급정거에 ego도 급제동해야 하는 상황(TTC)을 시험한다.
- 구간: 교차로 세트의 J54 구간(loop s 647.5–791.8, J54를 직진 통과, 경사 −0.4 %), 주차 차량 없음. 오른쪽은 계속 보도라 끼어들기 구성은 불가.
- 앞차: ego가 1 m 움직이면(`stage.arm_ego_s`) 12 m 앞에서 출발, 5 m/s(ego 순항 20 km/h보다 조금 느림)로 달리다
  loop s 764.2(J54_J2 정지점, 교차로 지난 road 7)에서 **4 / 6 / 8 m/s²**로 정지, 1 s 선 뒤 3 m/s²로 7 m/s까지 재출발
  (director `lead_brake`의 `then_accel_mps2`, 12-07 추가).
- 첫 시도(12-07, `results/j54b_brake_20261207_try1_lead_too_far`)는 앞차가 첫 tick 0.5 s 뒤 6 m/s로 출발해 제동 때 40 m 앞이었고, 두 planner 모두 거의 감속하지 않아 버렸다.
- 생성 `harness/build_j54_brake.py`(`configs/j54_brake_v1.csv`는 J54b만, `straight_v33_v5.csv`는 v4 + J54b).

## v6 / v7: 앞차 급정거(D2) 정리 (12-07, 최종은 v7)

- 문제: 지금까지의 D2는 앞차가 첫 tick 0.5 s 뒤(ego 출발보다 약 4 s 먼저) 6 m/s(ego 순항보다 빠름)로 출발해서, 제동 순간 31–39 m(G8 18–26 m) 앞에 있었다. ego는 멀리서 이미 선 앞차에 다가갈 뿐 급제동할 일이 없었다.
- 고친 버전(이름 끝 f, `harness/build_d2_fixed.py`): 앞차가 ego가 1 m 움직였을 때 12 m 앞에서 출발(`stage.arm_ego_s`)하고 5 m/s로 달린다. 나머지(제동 위치, 감속, 3 s 정지, 6 m/s 재출발)는 D2와 같다.
- 사용자 결정(12-07): G0·G4·G5는 주차 없는 고친 버전만(G0cf·G4cf·G5cf, 2·4 m/s²), G6은 이전 그대로(G6 D2·G6c D2, 설명용), G7 D2는 제외, G8은 경사를 고려해 4 m/s²를 빼고 고친 2 m/s²(G8f 주차 있음, G8cf 주차 없음).
- v7(같은 날 나중): 이전 G0c·G4c·G5c D2 2·4 6개를 "앞차가 멀리서 서는" 경우로 다시 넣음(PlanT 분모를 200 위로, 사용자 결정).
- J54b(위 절)까지 앞차 급정거는 21개: 고친 D2 8 + J54b 3 + 이전 구성 10(G0c·G4c·G5c·G6·G6c).
