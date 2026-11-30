# 버스 정류장 (bus_stop) — 45개

설정: `configs/bus_v33_v1.csv` · 그림: `figs/overview_bus.png`, 시나리오별 `figs/<id>.png`
생성: `harness/build_bus_scenarios.py` · overview: `harness/draw_overview_bus.py`

![overview](figs/overview_bus.png)

## 정류장 (구간 130 m, T_max 46.8 s)

| id | 정류장 | 버스 위치 경사 | 추월 차선 | 개수 |
|---|---|---|---|---|
| Bpower | 제2발전 | +6.2 % | 내리막 차선(xodr Shoulder) | 7 |
| B301 | 제1공학관 301 | −17.1 % | 반대 방향 주행 차선 | 14 |
| Bmat | 신소재공동연구소(J74 좌회전 직후) | +0.2 % | 반대 방향 주행 차선 | 10 |
| Bicee | 건설환경종합연구소(ICEE), 버스 앞 횡단보도 09 | +19.6 % | 내리막 차선(Shoulder) | 14 |

## 변형

| variant | 내용 | 파라미터 |
|---|---|---|
| A | 버스가 베이(주차 차선)에 정차, 차체가 차선 쪽 선을 p만큼 넘음 | p 0 / 1 m |
| A × 갓길 주차(B301, Bicee) | 추월하는 쪽 갓길 주차 대수 | none / sparse_gap / dense_gap / dense_abreast |
| B | 버스가 ego 차선에 정차, 22 s 뒤 6 m/s로 출발 | dwell 22 s |
| Bonc | B + 추월 차선 대향차(6 m/s)가 ego보다 \|dt\| s 먼저 버스 옆을 지남 | dt −3 / −6 s |
| C (B301, Bicee) | B + 추월 쪽까지 주차로 막힘: 기다렸다 따라가야 함 | T_max + 22 s |
| D | 베이의 버스가 ego 도착 ttc 초 전에 차선으로 빠져나옴(1 m/s², 6 m/s) | ttc 3 / 5 s |
| Aopp / Copp (Bmat) | A / B + 버스 맞은편 반대 차선에 정지 차량 | p 0 / 1 m / 막힘 |

- B·Bonc는 T_max를 늘리지 않았다: 버스 뒤에서 22 s 기다리면 TIMEOUT(영상 확인 후 기준 최종 결정 예정,
  `harness/rejudge_timeouts.py`로 재판정 가능).
- 대향차·버스는 ego에 반응하지 않는다.
