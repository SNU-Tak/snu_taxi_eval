# 버스 정류장 (bus_stop) — 46개 (12-07, v2는 49개)

설정: `configs/bus_v33_v3.csv`(12-07: v2에서 `<정류장>d` gap 12 s 3개 제외, 사용자 결정 - sampling은 모두 성공해서 가장 덜 어려운 타이밍을 뺌) · `configs/bus_v33_v2.csv`(12-02: B301 14개 제외, 새 케이스 14개 추가, 12-03 4개 더. v1은 기록용) · 그림: `figs/overview_bus.png`, 시나리오별 `figs/<id>.png`
생성: `harness/build_bus_scenarios.py`(Bpower·B301·Bmat·Bicee), `harness/build_extra_v33.py`(`*c`, `*d`) · overview: `harness/draw_overview_bus.py`

![overview](figs/overview_bus.png)

## 정류장 (구간 130 m, T_max 46.8 s)

| id | 정류장 | 버스 위치 경사 | 추월 차선 | 개수 |
|---|---|---|---|---|
| Bpower | 제2발전 | +6.2 % | 내리막 차선(xodr Shoulder) | 7 |
| ~~B301~~ | 제1공학관 301 — **12-02 공식 세트에서 제외**(노면 상태) | −17.1 % | 반대 방향 주행 차선 | 0 (v1 14) |
| Bmat | 신소재공동연구소(J74 좌회전 직후) | +0.2 % | 반대 방향 주행 차선 | 10 |
| Bicee | 건설환경종합연구소(ICEE), 버스 앞 횡단보도 09 | +19.6 % | 내리막 차선(Shoulder) | 14 |
| Bpowerc / Bmatc / Biceec | 위 정류장, 주차 차량 없음 | | | 3 / 3 / 3 |
| Bpowerd / Bmatd / Biceed | 위 정류장, ego가 정류장 칸에서 출발 | | | 3 / 3 / 3 |

## 변형

| variant | 내용 | 파라미터 |
|---|---|---|
| A | 버스가 베이(주차 차선)에 정차, 차체가 차선 쪽 선을 p만큼 넘음 | p 0 / 1 m |
| A × 갓길 주차(Bicee; v1은 B301도) | 추월하는 쪽 갓길 주차 대수 | none / sparse_gap / dense_gap / dense_abreast |
| B | 버스가 ego 차선에 정차, 22 s 뒤 6 m/s로 출발 | dwell 22 s |
| Bonc | B + 추월 차선 대향차(6 m/s)가 ego보다 \|dt\| s 먼저 버스 옆을 지남 | dt −3 / −6 s |
| C (Bicee; v1은 B301도) | B + 추월 쪽까지 주차로 막힘: 기다렸다 따라가야 함 | T_max + 22 s |
| D | 베이의 버스가 ego 도착 ttc 초 전에 차선으로 빠져나옴(1 m/s², 6 m/s) | ttc 3 / 5 s |
| Aopp / Copp (Bmat) | A / B + 버스 맞은편 반대 차선에 정지 차량 | p 0 / 1 m / 막힘 |

## 12-02·12-03 추가 케이스 (`harness/build_extra_v33.py`)

| id | 내용 | 파라미터 |
|---|---|---|
| `<정류장>c` | Bonc와 같고 주차 차량이 하나도 없음(대향차가 오는데 길이 비어 있음) | dt −3 / −4.5 / −6 |
| `<정류장>d` | ego가 정류장 칸(Parking 차선)에서 승객을 태우고 출발. 앞 10 m·뒤 1.5 m에 주차 차량이 있어 왼쪽 주행 차선으로 합류해야 하고, 그 차선으로 같은 방향 버스 4대가 25 km/h로 2대씩 지나감(첫 버스 앞범퍼는 ego 뒤 10 m, 쌍 안 간격 8 m, 쌍 사이 간격 gap_s). 버스는 ego t0부터 그 속도로 달림. 구간 100 m, T_max 36 + 15 s, `snap_spawn_to_map:=false` | gap 5 / 8 / 12 s |

- B·Bonc는 T_max를 늘리지 않았다: 버스 뒤에서 22 s 기다리면 TIMEOUT(영상 확인 후 기준 최종 결정 예정,
  `harness/rejudge_timeouts.py`로 재판정 가능).
- 대향차·버스는 ego에 반응하지 않는다.
