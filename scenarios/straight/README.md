# 직선·경사 주행 (straight) — 42개

설정: `configs/straight_v33_v2.csv` · 그림: `figs/overview_straight.png`, 구간별 `figs/<id>.png`
생성: `harness/build_general_v33.py` · overview: `harness/draw_overview_straight.py`

![overview](figs/overview_straight.png)

## 구간

G0(302 −25 % 내리막), G2(301 내리막), G4(J54 곡선), G5, G6, G7, G8(ICEE +19 % 오르막), 그리고 LOOP(한 바퀴 1.95 km).
모든 구간 왼쪽에 추월할 차선(반대 방향 주행 차선 또는 실제로는 반대 방향 차선인 Shoulder)이 있다.

## 변형

| variant | 내용 | 대상 |
|---|---|---|
| base | 주차 차량만 | 전 구간 + LOOP |
| D1 | 대향차가 중앙선을 0.3 / 0.5 m 넘어서 옴(6 m/s, 경로만 따라감) | 양방향 구간 G0, G2, G4 |
| D2 | 선행차가 2 / 4 m/s²로 급정거 → 3 s 정지 → 재출발 | G0–G8 |
| D3 | 선행차가 2 m/s²로 서서 120 s 정지(추월해야 함) | G0–G8 |
| D4 | 선행차가 5 km/h로 계속 감(추월해야 함) | G0–G8 |

## 판정 (general 모드)

T_max 실패가 없다. OFFROAD / ROUTE는 기록만 하고 에피소드를 끝내지 않으며, 판정선 통과(SUCCESS), 충돌, 길이 비었는데
20 s 정지(STALL), max(300 s, 3 × T_max) 초과(TIMEOUT_CAP)로 끝난다. T_max를 넘겨 통과하면 SUCCESS지만 "late"로 표시된다.
