# 횡단보도·무단횡단 (pedestrian) — 78개

설정: `configs/ped_v33_v1.csv` · 그림: `figs/overview_ped.png`, 시나리오별 `figs/<id>.png`
생성: `harness/build_ped_scenarios.py` (횡단보도 좌표: 맵 제작 자산 `~/Downloads/carla_assets`, 저장소에 없음)
· overview: `harness/draw_overview_ped.py`

![overview](figs/overview_ped.png)

## 위치

| id | 위치 | 충돌점 경사 |
|---|---|---|
| P302 | 302동 앞 횡단보도 | −25.5 % |
| P03 | J17 앞 횡단보도 | −10.0 % |
| P04 | J17 뒤 횡단보도 | −11.1 % |
| P06 | J54 쪽 횡단보도(곡선) | −0.4 % |
| P07 | J74 진입 횡단보도 | −0.4 % |
| P09 | 건설환경종합연구소(ICEE) 횡단보도 | +18.5 % |
| W200 | 무단횡단: 주차 차량 사이 틈(루프 s 200) | −2.5 % |

## 변형

- **횡단보도 6곳 공통(8개)**: 보행자가 보도에서 대기하다 1.25 m/s로 건넘.
  - 오른쪽 / 왼쪽 연석에서 출발 × ttc 6 / 4 / 2.5 s
  - 차선 한가운데에서 5 s 멈췄다 다시 감(ttc 4, T_max + 5 s)
  - 연석에서 대기만 하고 건너지 않음
- **뛰는 보행자(P302, P06, W200 각 9개)**: dash(걷다 차선 1.5 m 앞에서 3.5 m/s로 가속) / stand_dash(서 있다 바로 뜀) /
  hesitate(차선 가장자리에서 1.5 s 멈칫 후 뜀) × 보행자가 충돌점(ego 차선 한가운데)에 ego보다 1.5 / 1.0 / 0.5 s 먼저 도착.
- **W200 걷는 무단횡단(3개)**: 1.5 m/s, ttc 3 / 2 / 1.5 s. 출발 순간 주차 차량 사이에 스폰(GT 인식이라 미리 세워 두면 처음부터 보임).

ttc = 보행자가 ego 차선 가장자리에 닿는 순간 ego가 충돌점까지 걸리는 시간(경로 거리 / 속도). 출발 시점은 director가
매 틱 ego 속도로 계산한다(`harness/director.py` pedestrian release).

## 판정

**보행자 성공 = 충돌 없음**(사용자 결정). 가까이 지나가도 충돌이 없으면 SUCCESS. 보행자는 ego에 반응하지 않는다.
