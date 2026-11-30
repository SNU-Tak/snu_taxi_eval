# 교차로 횡단보도: 대향 차량 행렬 + 기다리던 보행자 (junction_pedestrian) — 6개

설정: `configs/jp_v33_v1.csv` · 그림: `figs/overview_jp.png`, 시나리오별 `figs/<id>.png`
생성: `harness/build_jp_scenarios.py` · overview: `harness/draw_overview_jp.py`

![overview](figs/overview_jp.png)

| id | 위치 | 경사 |
|---|---|---|
| JP17 | J17 바로 뒤 횡단보도 04, ego 직진 | −11.1 % |
| JP74 | J74 진입 횡단보도 07, ego는 건넌 직후 좌회전 | −0.4 % |

- 반대 차선으로 대향차 3대(2 s 간격, 6 m/s)가 횡단보도를 지나간다. 보행자는 반대편(대향 차선 쪽) 연석에서
  마지막 차가 지나가길 기다렸다가 1.4 m/s로 대향 차선 → ego 차선 순으로 건넌다.
- 마지막 대향차가 ego보다 `gap_s` = 10.5 / 9 / 7.5 s 먼저 횡단보도를 지나도록 출발 → 보행자가 ego 차선에 들어설 때
  ego까지 약 5.4 / 3.9 / 2.4 s(측정: gap − 5.1 s).
- 차량도 보행자도 ego에 반응하지 않는다. 판정은 교차로·보행자와 같다(충돌 없음 + 판정선 통과).
