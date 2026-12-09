# snu_taxi_eval — SNU 택시 최종 검증 시나리오

서울대 공대 윗길 맵(CARLA 0.9.16, 맵 v3.3)에서 로컬 플래너(sampling, PlanT)를 같은 조건으로 돌리는 폐루프 검증 세트와
실행 도구입니다. 시나리오는 5종류, **211개** 설정입니다(공식 207 = 211 − LOOP − EXCLUDED 3). 세트 v2 205개(12-03 확정)에서 12-07 최종본으로 바뀐 점:
- JP74 → JP74f(`harness/build_final_sets.py`)
- 직선 v7(`harness/build_d2_fixed.py`): 앞차 급정거(D2)를 앞차가 ego에 맞춰 출발하도록 고친 G0cf·G4cf·G5cf(주차 없음, 2·4 m/s²)·G8f·G8cf(2 m/s²), J54 평지 앞차 비상 정지 J54b 4·6·8(`harness/build_j54_brake.py`), G0c·G4c·G5c·G6·G6c D2는 이전 그대로(앞차가 멀리서 섬), G7 D2와 G0/G4/G5 주차 D2·G8 4 m/s²는 제외
- 버스 v3: 정류장 출발 `<정류장>d`에서 가장 쉬운 버스 간격 12 s를 빼서 9 → 6
- P07g를 EXCLUDED로(보행자가 ego 옆으로 들어옴, 두 planner 공통) 세트가 만들어진 과정은 아래 "세트 이력"에 있습니다.

| 종류 | 폴더 | 설정 파일 | 개수 | 내용 |
|---|---|---|---|---|
| 교차로 | [scenarios/junction](scenarios/junction) | `configs/jct_v33_v7.csv` | 36 | J17·J54(합류), J67·J74(좌회전, 교차): 통과 / 측면 차량 dt·속도 / 선행차 정지 |
| 횡단보도·무단횡단 | [scenarios/pedestrian](scenarios/pedestrian) | `configs/ped_v33_v2.csv` | 85 | 횡단보도 6곳 + 무단횡단 1곳, 걷기·뛰기·멈칫·중간 정지·대기·3명 동시 |
| 교차로 횡단보도 | [scenarios/junction_pedestrian](scenarios/junction_pedestrian) | `configs/jp_v33_v2.csv` | 6 | 대향차 3대가 지나간 뒤 기다리던 보행자가 건넘(12-07: JP74 → JP74f) |
| 버스 정류장 | [scenarios/bus_stop](scenarios/bus_stop) | `configs/bus_v33_v3.csv` | 46 | 정류장 3곳: 베이 정차 / 차선 정차 / 대향차(주차 있음·없음) / 버스 출발 / 갓길 주차 / ego 정류장 출발(gap 5·8 s) |
| 직선·경사 | [scenarios/straight](scenarios/straight) | `configs/straight_v33_v7.csv` | 38 | 6구간(−25 % ~ +19 %) + 한 바퀴: 중앙선 침범 / 앞차 급정거(고친 D2 8, J54b 3, 이전 구성 10) / 정지 선행차 |

종류마다 폴더에 README와 전체 지도 overview(`figs/overview_*.png`), 시나리오별 배치도(`figs/<id>.png`)가 있습니다.

<p>
<img src="scenarios/junction/figs/overview_jct.png" width="19%">
<img src="scenarios/pedestrian/figs/overview_ped.png" width="19%">
<img src="scenarios/junction_pedestrian/figs/overview_jp.png" width="19%">
<img src="scenarios/bus_stop/figs/overview_bus.png" width="19%">
<img src="scenarios/straight/figs/overview_straight.png" width="19%">
</p>

## 대표 영상

공식 세트 밖의 challenge loop·발표 장면 두 개입니다(추적 시점, 배속, 854×480으로 줄임). 그림을 누르면 mp4가 열립니다.

| CL2: sampling planner, 루프 한 바퀴 (1,947 m, 8배속) | SH1: PlanT `sim_v13h`, 붐비는 거리 (4배속) |
|---|---|
| [<img src="media/CL2_sampling_chase_8x.jpg" width="100%">](media/CL2_sampling_chase_8x.mp4) | [<img src="media/SH1_PlanT_chase_4x.jpg" width="100%">](media/SH1_PlanT_chase_4x.mp4) |
| 이벤트 8개 + 정류장 3곳 정차·출발(뒤에서 버스). SUCCESS, 411 s | 보행자 15, 대향차 9. SUCCESS, 83 s |

나머지 episode 영상은 `harness/run_all.sh ... --record-video`로 다시 만들 수 있습니다(아래 "영상").

## 세트 이력

| 단계 | 시나리오 | sampling planner | 결과 | 바뀐 것 |
|---|---|---|---|---|
| design doc 1차 (11-20) | 일반 주행 직선 구간 G2·G6: base, D1 대향차 침범, D2 앞차 급제동, D3 정지차 (6개, 이 레포 이전의 하네스) | `1d45fe5` 첫 버전 | 6/6 | 직선만 봄. 교차로·정류장·보행자 장면을 더하기로 함 |
| 세트 v1 (12-01) | 211개: 교차로 40, 보행자 78, 교차로 횡단보도 6, 버스 45(정류장 4곳), 직선 42(D4 5 km/h 앞차 포함) | `1be794e`, `d445d8c` | 197/211, 영상 검토 후 공식 173/178 | 아래 v2 변경의 근거 |
| 세트 v2 (12-03) | 205개 | PR #1 `a8a173f`, PR #2 `d09c0b4` | 공식 200/202 | 아래 |
| **최종 세트 (12-07)** | 211개(이 README, 공식 207) | `d09c0b4` | **공식 206/207 (99.5 %)**, PlanT(arm `PF`) 192/205 (93.7 %, SIM_ERROR 2 제외) | 맨 위 목록. 박스 접촉은 영상 검토 라벨 기준 |

v1 → v2 (영상 검토, 12-02):
- 뺀 것:
  - 301 정류장 구역(B301 14, G2 7): 노면 문제
  - 5 km/h 앞차 D4(6), 2 m/s 앞차 J2 slow(4): 추월하지 않는 설계라 시간만 넘김
- 더한 것(25):
  - `<정류장>c` 9: 대향차, 주차 없음
  - `<횡단보도>g` 7: 보행자 3명
  - `<정류장>d` 9: ego가 정류장에서 출발, 뒤에서 버스 2+2대
- 판정:
  - 박스 접촉은 표시만(`CHECK VIDEO`), 영상으로 정한 라벨은 `manual_labels.csv`
  - 지도 보정(`judge_map_fixes.yaml`)
  - 공식 통계에서 LOOP 제외
- v1·v2 공통 178개: SUCCESS 173 → 177(남은 실패 J74_J1 dt 0). 새로 더한 25개 중 공식 24개: 23 SUCCESS(P07g 충돌)
  - 고쳐진 것: 대향차 앞 정지(Bpower Bonc −3), 좁은 틈 가장자리(Bpower Bonc −6), 정차 버스 추월(Bicee B),
    뛰어드는 보행자(P06 dash 0.5)
  - v2 작업 중 생긴 회귀(P06 hesitate ttc 1, 보행자 "그대로 지나감" 기준 3 m/s²)는 PR #2(6 m/s²)로 고침

### 번외(+) 세트 (12-05)

- **12-07: 15개 모두 공식 세트에 합쳤습니다**(`configs/jp_v33_v2.csv`, `configs/straight_v33_v4.csv`, `harness/run_all.sh`가 사용). 아래는 기록용입니다.
- 공식 v2(205개)와 따로 보고하던 15개입니다. PlanT PPO 학습·평가 때 없던 경우라 v2 통계에 섞지 않습니다.
- 생성: `harness/build_plus_v1.py`
- 결과(sampling `d09c0b4`): `reference/plus_v1_A0v2_20261205.csv`, 15/15 SUCCESS

| 설정 파일 | 개수 | 내용 |
|---|---|---|
| `configs/straight_plus_v1.csv` | 12 | `G{0,4,5,6,7,8}c`: D2(앞차 2 / 4 m/s² 급정거 → 3 s 정지 → 재출발)를 주차 차량 없이 |
| `configs/jp_plus_v1.csv` | 3 | `JP74f`: JP74 수정본(아래), gap 10.5 / 9 / 7.5 s |

**JP74f를 만든 이유:**
- JP74는 12-01 ~ 12-04 12번 모두 보행자가 건너지 않았습니다.
  - J74에서 우회전해 나오는 첫 대향차가 코너를 안쪽으로 돌았습니다(횡단보도에서 중심 y ≈ 582.7, 차선 중심 584.2).
  - 이 차가 y 581.72에서 기다리던 보행자를 쳐서 넘어뜨렸습니다(녹화 파일로 확인).
- JP74의 SUCCESS는 대향차 사이 주행으로는 유효합니다. 다만 보행자 대응은 검증하지 못했습니다. 공식 200/202는 그대로입니다.

**JP74f에서 바꾼 것:**
- 보행자 대기 위치를 1.5 m 뒤로 옮겼습니다.
- `release.after_and_ego`(director, 기본 꺼짐)를 켰습니다.
  - 마지막 차가 지나간 뒤에도, ego 도착 `ped_ttc` = gap − 5.1 s 전까지 기다렸다 출발합니다.
  - 이 옵션이 없으면 ego가 대향차 때문에 44–55 m 앞에 서 있는 동안 보행자가 다 건너가 버렸습니다.

직선 G0·G4–G8 그림 제목도 v3 config에 실제로 있는 변형으로 다시 그렸습니다(D4 삭제). YAML은 그대로이고, 시나리오 해시도 바뀌지 않습니다.

```bash
harness/run_detached.sh results/x/straight/launcher.log --configs configs/straight_plus_v1.csv --set straight_plus \
  --phase full --out results/x/straight --scenario-dir scenarios/straight --arms P9 --port 3000 --deadline 2026-12-31T00:00
harness/run_detached.sh results/x/jp/launcher.log --configs configs/jp_plus_v1.csv --set jp_plus \
  --phase full --out results/x/jp --scenario-dir scenarios/junction_pedestrian --arms P9 --port 3000 --deadline 2026-12-31T00:00
```

## 공식 세트 밖: challenge loop·발표 장면

공식 통계에 넣지 않는 시연·스트레스용 설정입니다. 같은 하네스(`harness/run_all.sh`가 아니라 `harness/run_detached.sh`)로 돌립니다.

| 폴더 | 설정 파일 | 내용 |
|---|---|---|
| [scenarios/challenge](scenarios/challenge) | `configs/challenge_v1.csv`(CL1), `configs/challenge_v2.csv`(CL2) | 한 바퀴(1,947 m)에 기존 시나리오를 이어 붙인 루프. CL2는 정류장 3곳 정차·출발(뒤에서 버스) 포함 |
| [scenarios/showcase](scenarios/showcase) | `configs/showcase_v1.csv` | SH1 붐비는 거리(보행자 15, 대향차 9), SH2 대향차 U턴 |

장면 점검 도구: `python3 harness/check_run.py RUN_DIR`(recording.log에서 보행자 접촉·넘어짐·멈춤, 주차 차량 겹침).

## 공통 조건

- **맵·서버**: CARLA 0.9.16 패키지 빌드(맵 v3.3, `snu_eng_upper`), 동기 모드 0.05 s 틱(시뮬레이션 20 Hz). 서버 FPS 상한 10이라
  실제 시간은 시뮬레이션 시간보다 2배 이상 느립니다.
- **ego**: `vehicle.snu.zoox`(3.63 × 1.90 m, 4륜 조향). 시작·목표는 시나리오 YAML의 `ego.start`, `ego.planner_goal`.
- **인식**: CARLA GT가 `/perception/objects`(map frame, 절대 속도, 크기, class)로 거리 제한 없이 들어오고, 각 플래너가 자기
  범위로 자릅니다. 차선 지도는 offline map(`snu_upper_eng_v1_sp`, Driving + Shoulder + Parking).
- **제어 체인(모든 플래너 공통)**: 플래너 → `PlannerCommand`(가속도, 곡률, 5 Hz) → `snu_taxi_actuation`(경사 피드포워드 × 0.78,
  zoox 페달맵, throttle 상한 1.0) → 하위 제어기 → CARLA.
- **공통 속도 상한** `speed_cap_mps: 11.11`(40 km/h, `harness/common_args.yaml`): 이 속도 이상이면 actuation이 가속 명령을 0 이하로
  자릅니다. 결과를 막지 않도록 30 km/h에서 40 km/h로 올렸습니다(12-01).
- **다른 차량·보행자**: `harness/director.py`가 시나리오 YAML대로 스폰·출발시키며 ego에 반응하지 않습니다(정해진 경로·속도).
  출발 시점은 ego의 현재 속도로 매 틱 계산(교차로 `arrival_offset`, 보행자 `pedestrian`, 버스 `dwell` / `ttc_go` 등).

## 판정 (`harness/judge_rules.py`)

에피소드마다 먼저 일어난 하나가 결과입니다.

| 라벨 | 조건 |
|---|---|
| SUCCESS | 판정선을 기대 출구 차선 안(±1.75 m)에서 통과 |
| COLLISION_VEHICLE / _PEDESTRIAN / _STATIC | ego 충돌 센서 이벤트. **보행자 시나리오의 성공 기준은 충돌 없음** |
| OFFROAD | 차체 모서리가 주행 가능 차선(Driving / Shoulder / Parking) 밖에 0.1 s 이상 |
| ROUTE | 허용 도로 밖 1 s 이상 |
| TIMEOUT | T_max(0.36 s/m × 구간 길이, 시나리오에 따라 + 정지 시간) 안에 판정선 미통과 |
| STALL / TIMEOUT_CAP | 직선 세트(general 모드)만: 길이 비었는데 20 s 정지 / max(300 s, 3 × T_max) 초과 |
| SIM_ERROR / STACK_FAIL | 서버·스택 문제(자동 재실행 최대 2회) |

### 통계 전 검토 (12-02)

- 판정기는 ego 충돌 센서 외에, 다른 차·보행자와 박스가 0.1 s 이상 겹치면 메모에 `CHECK VIDEO`를 남깁니다(라벨은 그대로).
  센서가 놓친 충돌(물리 없는 상대 등)과 거울 때문에 박스만 겹친 경우가 섞여 있어 영상으로 정합니다.
- 영상으로 정한 라벨은 결과 폴더의 `manual_labels.csv`(config_id, arm, label, note)에 적고, `harness/review_episodes.py RUN_DIR`로
  `episodes_reviewed.csv`를 만듭니다. `EXCLUDED`는 공식 통계에서 뺍니다. 보행자가 ego 옆으로 걸어 들어와 닿은 경우는 EXCLUDED.
- **공식 통계** = 최종 행 205개에서 `EXCLUDED`와 한 바퀴 주행 `LOOP`(시연용, 시험 케이스 아님)를 뺀 것. `review_episodes.py`가
  arm별·세트별로 셉니다.
- 지도 보정: CARLA가 차선을 찾지 못하는 곳(J74 출구의 Parking 차선, road 7의 0.2 m 틈)은 판정에서 도로로 봅니다
  (`harness/judge_map_fixes.yaml`). 스택·플래너는 이 파일을 읽지 않습니다.

## 플래너 연동

두 플래너 모두 같은 입력(localization odometry, route_planner 중심 경로, `/perception/objects`, 목표)을 받고 같은
`PlannerCommand`를 내므로, 실행 때 `planner:=` 인자만 바뀝니다. arm 정의: `harness/arms.yaml`.

### Sampling planner — arm `A0v2` (`planner:=sampling`, 패키지 `snu_taxi_sampling_planner`)

세트 v2 기준 결과(`reference/sampling_A0v2_20261204.csv`, 공식 **200/202**)는 main `d09c0b4`(PR #2, 12-04)입니다.
보행자가 나오는 세트(보행자 85 + 교차로 횡단보도 6)는 이 버전으로, 나머지 세트는 보행자 규칙만 다른 `a8a173f`(PR #1)로 돌렸습니다.
남은 실패: J74_J1 dt 0 v_o 6(교차로 안에서 정지한 ego를 교차 차량이 받음), P07g(옆에서 친 보행자, 설 수 있었던 것으로 보고 충돌로 셈).
아래 표는 현재 main 기준입니다.

| 항목 | 값 |
|---|---|
| 순항 속도 | `v_nom` 5.56 m/s(20 km/h). 위기 회피 때만 30 km/h까지(아래 escape) |
| 인식 범위 | PlanT v9과 같음: PlanT 타원(옆·뒤 50 m, 앞쪽 배율 2) ∩ ego 중심 64 m 원 → 앞 64 m, 옆·뒤 50 m(`object_range`, `object_range_front_scale`, `object_range_max`) |
| 후보 경로 | 기준선 Frenet lattice: 횡오프셋 −4…+4 m(0.5 m, 중앙 ±1 m는 0.25 m) × 전이 길이 3개 = 63개, 길이 max(8 s × v_nom, 40 m) |
| 충돌 검사 | 시각을 맞춘 박스 대 박스(여유 앞뒤 0.3 m, 옆 0.4 m; 빈 경로가 없으면 옆 0.2 m로 다시 보고 3 m/s 이하로 통과) |
| 예측 | 도로 방향 차량은 기준선을 따라 휘는 Frenet 등속, 가로지르는 차·보행자는 직선 등속 |
| 같은 방향 앞차 | 피하지 않고 따라감(3 s 넘게 멈추면 장애물로 보고 추월) |
| 뒤에서 오는 차 | ego와 같은 통로의 뒤차는 뒤따르는 차로 봄. 그 밖의 뒤차(들어갈 차선의 차)는 1 s·속도 + 2 m 앞당겨, 그 차 쪽으로 다가가는 경로(차로 변경·정류장 출발)의 충돌 검사에 넣음: 간격이 없으면 기다림. 차선을 유지하다 뒤에서 받힐 것 같으면 escape |
| 막힘 | 실제로 설 자리에 서도 안 맞는 경로로 정지. 서도 맞으면 escape: 30 km/h까지 2.5 m/s² 가속 시간표로 빈 경로를 찾고, 그것도 없으면 충돌이 가장 늦은 경로(evade) |
| 보행자 | 앞질러 가지 않음(escape·evade 제외). 도로(횡단보도 포함) 위, 앞 범퍼 앞 30 m 안의 보행자가 ego 통로(차폭/2 + 0.5 m)에 들어오는 시각이 ego가 그 선을 빠져나가는 시각 + 0.5 s보다 이르고 6 m/s²로 그 앞에 설 수 있으면 10 km/h 이하 + 7 m 앞 정지. 보행자 접근 속도는 최소 1.25 m/s로 봄. 보도 위면 충돌 검사만. 횡단보도 위치는 쓰지 않음 |
| 도로 끝 | 주행 가능 차선(Driving·Shoulder·Parking) 전체의 바깥 가장자리까지 0.6 m보다 가까우면 거리에 비례한 비용(400·(0.6−d)²·s), 모서리는 도로 안 |
| 가속 | 위로 1.5 m/s²(escape 2.5), 아래로 −8 m/s²까지 |

자세한 내용: `snu_taxi_sampling_planner/README.md`.

### PlanT 플래너 — arms `A1`…`A4`, `A1v4` (`planner:=rl`, 패키지 `snu_taxi_rl_planner`)

학습된 PlanT-Flow 정책(SNU_Tak 체크포인트, `rl_checkpoint:=runs/...`)을 5 Hz로 돌립니다.

아래 "v9 이후"가 v9 체크포인트의 학습 조건이자 실행 설정입니다(12-01 확정). A1…A4는 왼쪽 열 그대로. v9 학습 데이터
(SNU_Tak `bev-history`의 `sim_v9h`, 12-02)는 공개됐고, 학습한 체크포인트는 아직 없습니다(12-03).

| 항목 | A1…A4, A1v4 | v9 이후 |
|---|---|---|
| 제한 속도 | `rl_speed_limit_kmh`(기본 30 km/h). 정책 입력으로 들어가고, 체인 상한은 공통 속도 상한(40 km/h)이 우선 | 같음: `rl_speed_limit_kmh:=30`, 공통 `speed_cap_mps` 11.11 그대로 |
| 순항 속도 | 제한 속도까지 | **20 km/h**(12-01 합의, sampling의 `v_nom`과 같음): 학습 데이터(SNU expert)가 20 km/h로 달리고, 저속 페널티 기준도 min(제한, 20 km/h). 과속 기준은 제한 속도 그대로. 제한 속도 입력은 위처럼 30, 별도 실행 인자 없음 |
| 인식 범위 | 타원: 앞 100 m, 옆·뒤 50 m(`RANGE 50`, 앞쪽 배율 2). 가까운 순으로 최대 40개, class는 차량 / 보행자 / 기타 | 같은 타원 **그리고** ego 중심 거리 64 m 이내(원형, 정사각형 아님): 앞 64 m, 옆·뒤 50 m. 최대 40개, class 같음 |
| 가속도·곡률 | 정책 출력 a ±8 m/s², κ ±0.46 1/m | 같음. 추가 clip 없이 actuation 기본값(`a_max` 8, `hard_brake` −5 → 정지 요청 = 브레이크 1.0 ≈ −11 m/s², throttle 상한 1.0 ≈ +3.2 m/s², `grade_gain` 0.78). 학습 체인이 이 값으로 측정됨 |
| 경로 입력 | 기준선 위 2.5…21.5 m 앞 20점 | 같음 |
| 주행 가능 영역 | offline map 래스터에서 32방향 거리(최대 30 m) | PlanT BEV 128 × 128(0.5 m, 도로 / 보도 / 차선) + 지난 5개 결정(1 s)의 history. 노드 쪽은 `snu_taxi_rl_planner`의 `bev_obs.py`(12-02)가 plantsim 배포 함수로 만들고, `plant2_root:=<bev-history checkout>`으로 고름 |
| 안전 투영 | 경로 60 m 앞 ego 통로 안 가장 가까운 물체와의 TTC가 2 s 미만이면 정지거리로 가속 상한(보행자는 통로 +1 m, 다가오는 대향차 제외) | 같음(`rl_safety_projection:=true`) |
| 목표 정지 | 규칙(`goal_accel_cap`) | 같음. 목적지 거리 입력은 100 고정(정책이 쓰지 않음) |

PlanT는 이후 BEVFusion 입력을 받을 예정이라 인식 범위(lab BEVFusion은 ±54 m 정사각형)를 그에 맞출 수 있습니다.

## 최종 결과 재현 (보고서 수치, 12-07)

보고서·발표의 CARLA 수치는 아래 기준 결과에서 나옵니다. 쓴 코드 버전은 [SNU-Tak/snu_taxi](https://github.com/SNU-Tak/snu_taxi) README의
"최종 보고서 재현" 표, 맵은 같은 README의 "CARLA 맵"에 있습니다.

| 파일 | 내용 |
|---|---|
| `reference/final_20261207.csv` | 211개 × arm 2개(`A0v2` sampling, `PF` PlanT `sim_v13h`): 판정기 라벨, 최종 라벨, 검토 메모, 출처 episode |
| `reference/checkpoint_fail_scenes.csv` | 보고서 Table III의 CARLA 열: 학습 단계별 체크포인트 5개 + sampling planner를 같은 10개 장면(G6·G7·G8, Bmat)에서 돌린 판정기 라벨과 출처 episode(체크포인트는 12-04 ~ 12-07 하네스, sampling은 최종 실행) |
| `reference/final_20261207_rear_filter.csv` | PlanT `sim_v13h` + 후방 TTC 필터(`PLANTSIM_REAR_GUARD=1`), 같은 211개: 판정기 라벨, 최종 라벨(EXCLUDED·SIM_ERROR는 본 실행과 같게, 박스 접촉은 영상 검토로 판정기 라벨 유지, G4cf decel 2 갓길 모서리 OFFROAD → SUCCESS), 출처 episode. 공식 205개 중 196 SUCCESS(95.6 %) |
| `reference/final_20261207_manual_labels.csv` | 영상 검토로 정한 라벨 20개(`config_id,arm,label,note`, arm이 비면 모든 arm) |
| `reference/final_20261207_metrics.csv` | episode별 승차감 지표(`harness/episode_metrics.py` 열) |
| `reference/final_20261207_samples.csv.gz` | 이동 중 샘플(평활 종가속, jerk): 가속·감속 비율, RMS, p95를 모든 샘플에서 계산하는 데 씀 |
| `reference/final_20261207_failure_causes.csv` | 실패 14건(sampling 1, PlanT 13)의 원인과 뒤·옆 차량 여부(영상 검토) |

```bash
python3 harness/final_tally.py --fig success_per_set.png
# 종류별 성공률(95 % CI), McNemar 검정, 실패 원인, 승차감 평균(각자 성공분 / 짝)과 짝 192개의 가속·감속 세부, 그림
```

결과: sampling **206/207 (99.5 %)**, PlanT **192/205 (93.7 %**, SIM_ERROR 2 제외). 직접 다시 돌려 비교하려면(아래 "준비" 후)
`harness/run_eval.sh` 한 명령으로 돌립니다(아래 "실행 0."):

```bash
harness/run_eval.sh results/repro --rl-python <PlanT 환경의 python>          # 211개 × 2 arm, arm당 약 4–5시간
harness/run_eval.sh results/repro_j17 --scenario J17_J1 --scenario J17_J2   # 몇 개만
```

결과는 `results/repro/share/result.md`입니다. 안에서 하는 일은 `run_all.sh` → `review_episodes.py --ref ... --ref-judge`에 해당하는
대조 → `episode_metrics.py` → `final_tally.py`이고, 각각 따로 돌려도 됩니다.
- `--ref-judge`는 판정기 라벨끼리 비교합니다. 새 실행에는 영상 검토가 없기 때문입니다.
  - 기준 결과의 PlanT 공식 config 가운데 9개는 영상 검토로 라벨을 바꿨습니다. 충돌 센서가 놓친 박스 접촉 6개는 충돌로, 판정 맵 빈틈으로 난 OFFROAD 1개는 SUCCESS로, 정차 버스와 박스가 겹쳐 PlanT 스택에 빈 경로가 없던 시나리오 문제 2개(영상상 접촉 없음)는 SIM_ERROR로 바꿨습니다.
  - 판정기 라벨만으로 세면 PlanT는 196/207입니다.
- `final_tally.py`는 기준 결과의 211개만 세고, 거기서 EXCLUDED인 3개(보행자가 ego 옆으로 걸어 들어옴)를 새 실행에서도 뺍니다.
- 스택은 ROS 노드들이 시뮬레이션 시간에 맞춰 따로 돌아서 실행마다 완전히 같지는 않습니다. 정지·출발 시점이 경계인 장면은 라벨이 바뀔 수 있습니다.

## 준비

1. **워크스페이스**: ROS 2 Humble, Python 3.10. `term_project/src/` 아래에 이 레포와 스택 레포를 clone하고 빌드합니다.
   보고서 결과에 쓴 커밋은 [SNU-Tak/snu_taxi](https://github.com/SNU-Tak/snu_taxi) README의 "최종 보고서 재현" 표에 있습니다.

   | 레포(SNU-Tak) | 폴더(`src/`) | 비고 |
   |---|---|---|
   | `snu_taxi_eval` | `snu_taxi_eval` | 이 레포 |
   | `carla_snu_taxi_project` | `carla_snu_taxi_project` | bringup·launch |
   | `snu_taxi_actuation`, `snu_taxi_perception`, `snu_taxi_offline_route`, `snu_taxi_interfaces` | 같은 이름 | |
   | `carla-ros-bridge`, `ros-carla-msgs` | 같은 이름 | |
   | `snu_taxi_sampling_planner`, `snu_taxi_rl_planner` | 같은 이름 | 플래너 노드 |
   | `SNU_Tak_RL` | `SNU_Tak` | PlanT 학습 코드·체크포인트(`plant2_root`). 최종 정책 `checkpoints/sim_v13h/sim_v13h_rl_00300.pt`(git LFS) |

   ```bash
   cd term_project && source /opt/ros/humble/setup.bash
   colcon build --symlink-install     # SNU_Tak은 COLCON_IGNORE라 빌드되지 않음
   ```
2. **서버**: `snu_upper_eng_v3.3.tar.gz`(받는 법: [SNU-Tak/snu_taxi](https://github.com/SNU-Tak/snu_taxi) README "CARLA 맵")를 풀고,
   `CarlaUE4.sh`가 있는 그 폴더를 지정합니다. 하네스가 서버를 띄우고, 메모리가 커지면 다시 띄웁니다.
   ```bash
   export SNU_TAXI_CARLA_DIR=/path/to/snu_upper_eng_v3.3   # 또는 실행 때 --server-dir
   ```
3. **파이썬 패키지**(시스템 python3: 하네스와 스택): 서버와 같은 빌드의 `carla` wheel과 하네스 의존성.
   ```bash
   pip install --user "$SNU_TAXI_CARLA_DIR"/PythonAPI/carla/dist/carla-0.9.16-cp310-cp310-linux_x86_64.whl
   pip install --user networkx numpy pyyaml pillow
   sudo apt install ffmpeg                                # --record-video를 쓸 때만
   ```
4. **PlanT만**: torch가 든 python 환경(GPU). `SNU_Tak_RL`의 `tools/setup_env.sh`가 conda 환경 `plant2`를 만들고 LFS 체크포인트를
   받습니다. launch는 실행 전에 세 경로를 확인하고 없으면 CARLA를 건드리기 전에 멈춥니다.

   | launch 인자 | 기본값 | 내용 |
   |---|---|---|
   | `plant2_root` | `term_project/src/SNU_Tak` | `drivesim/plantsim.py`가 있는 SNU_Tak checkout. BEV 체크포인트는 그 checkout의 `carla_garage/birds_eye_view/maps_2ppm_cv/snu_eng_upper.h5`도 읽음 |
   | `rl_checkpoint` | `checkpoints/sim_v13h/sim_v13h_rl_00300.pt` | 정책 `.pt`(arm `PF`와 같은 파일). 상대 경로는 `plant2_root` 기준 |
   | `rl_python` | `~/venvs/plant2/bin/python` | 정책 노드를 띄울 python. conda 환경이면 `--set-arg rl_python=$(conda run -n plant2 which python)` |

   체크포인트 형식(옛 레이캐스트 / v9 이후 BEV + history)은 노드가 `.pt`에서 알아서 고릅니다.
5. 맵 OpenDRIVE는 따로 받을 필요가 없습니다. 첫 실행 때 `run_batch.py`가 서버에서 받아 `.cache/`에 둡니다.

## 실행

모든 명령은 이 레포 폴더(`term_project/src/snu_taxi_eval`)에서 실행합니다.

### 0. 한 명령으로 (`harness/run_eval.sh`)

세트를 순서대로 돌리고, 세트가 끝날 때마다 결과 보고서를 다시 씁니다. 옵션 전체는 인자 없이 실행하면 나옵니다.

```bash
export SNU_TAXI_CARLA_DIR=/path/to/snu_upper_eng_v3.3                  # 또는 --server-dir
harness/run_eval.sh results/eval_full                                    # 5개 세트 211개, arm A0v2·PF
harness/run_eval.sh results/eval_j17 --scenario J17_J1 --scenario J17_J2 # 시나리오만 (config_id가 'J17_J1__'로 시작)
harness/run_eval.sh results/eval_ped --sets pedestrian --arms PF --video # 세트·arm 고르기, 영상
harness/run_eval.sh results/eval_one --sets junction --only '^J17_J1__dt=-1\.5,v_o=6$'   # config 하나
```

| 옵션 | 내용 |
|---|---|
| `--arms A0v2,PF` | `harness/arms.yaml`의 arm(쉼표로 구분). 기본은 sampling + 최종 PlanT |
| `--sets "..."` | 돌릴 세트와 순서. 기본 `junction pedestrian junction_pedestrian bus_stop straight` |
| `--scenario ID` / `--only REGEX` | 시나리오 / config_id 정규식으로 좁히기(여러 번 쓸 수 있음) |
| `--rear-filter` | PlanT 후방 TTC 필터(`PLANTSIM_REAR_GUARD=1`, 보고서 `PF` 수치에는 없음) |
| `--video` | episode 영상(arm 하나 전체에 약 40 GB) |
| `--server-dir DIR`, `--rl-python PY` | CARLA 패키지 폴더, PlanT 노드용 python |

- 결과 폴더
  - `share/result.md`: 세트별 진행, 성공률(95 % CI)·승차감 표, 기준 결과(12-07)와 판정기 라벨 비교, SUCCESS가 아닌 episode
  - `share/versions.md`: `<ws>/src`의 저장소별 commit(커밋·push 안 된 변경은 경고하고 `internal/uncommitted/`에 patch), 맵·체크포인트·설정 해시, 환경, 스크립트 해시
  - `share/`에는 이 밖에 `tally.txt`, `episodes_reviewed.csv`, `episode_metrics.csv`, 끝난 뒤 `SHA256SUMS`
  - `internal/`: `eval.log`, `condition.json`, `runs/<set>/`(episode 폴더)
- 같은 폴더로 다시 실행하면 끝난 episode는 건너뛰고 이어서 돌립니다. 세트·시나리오를 더할 수도 있습니다. arm과 후방 필터는 폴더마다 하나로 고정됩니다.
- Ctrl+C를 누르면 진행 중인 episode를 정리하고 멈춘 뒤 보고서를 씁니다. 중단된 episode는 SIM_ERROR로 남고, 다시 실행하면 다시 돌립니다.
  하네스가 띄운 CARLA 서버(포트 3000)는 끝날 때 끕니다. 시작 전부터 떠 있던 서버는 그대로 둡니다.
- 영상으로 라벨을 정하려면 `internal/runs/manual_labels.csv`(`config_id,arm,label,note`)에 적고 `python3 harness/eval_report.py report <폴더>`를 실행합니다.

아래 1–4는 같은 일을 단계별로 하는 방법입니다.

### 1. 플래너를 arm으로 등록

arm = 플래너 + launch 인자 묶음(`harness/arms.yaml`). sampling은 `A0v2`가 이미 있습니다. PlanT 체크포인트는 맨 아래
`P9` 틀을 복사해 이름을 바꾸고 두 경로를 같은 파일로 맞춥니다(아래 경로는 예시).

```yaml
  P9:                                                      # 체크포인트마다 다른 이름
    checkpoint_path: src/SNU_Tak/runs/sim_v9h/rl/rl_00550.pt   # term_project 기준(실행 전 존재 확인)
    args: {planner: rl, rl_checkpoint: runs/sim_v9h/rl/rl_00550.pt}   # plant2_root 기준. 절대 경로도 됨
```

`plant2_root`·`rl_python` 등이 기본값과 다르면 `args`에 넣거나 실행 때 `--set-arg rl_python=/path/to/python`으로 줍니다.
파일이 없으면 그 arm은 빠지고, 남은 arm이 없으면 실행이 멈춥니다(`launcher.log`에 이유).

### 2. 한두 건으로 확인 (`--only`)

`--only`는 config_id 정규식입니다(여러 번 쓸 수 있음). config_id는 `configs/*.csv` 첫 열, 영상은 `--record-video`.

```bash
SETS="junction pedestrian" harness/run_all.sh results/p9_smoke P9 --record-video \
  --only '^J17_J1__dt=-1\.5,v_o=6$' --only '^P09__variant=right,ped_mode=wait,ttc=0$'
```

에피소드 하나에 1–2분(서버 FPS 상한 10이라 시뮬레이션보다 느림), 서버 첫 기동에 30초쯤 걸립니다.

### 3. 세트·전체 실행 (`harness/run_all.sh`)

```bash
harness/run_all.sh OUT_DIR ARMS [run_batch 인자...]
harness/run_all.sh results/p9_full_20261210 P9 --record-video            # 205개 전부, 약 4–5시간(영상 포함)
SETS="pedestrian junction_pedestrian" harness/run_all.sh results/p9_ped P9   # 일부 세트만
```

- 세트 이름: `junction pedestrian junction_pedestrian bus_stop straight`(기본 전부, 이 순서). 세트마다 `run_batch.py`를
  띄우고 끝나면 다음 세트로 갑니다. 진행은 `OUT_DIR/run_all.log`, 세트별 `OUT_DIR/<set>/launcher.log`.
- **이어 하기**: 같은 명령을 다시 실행하면 `episodes.csv`에 이미 있는 에피소드는 건너뜁니다. 그래서 플래너를 고친 뒤에는
  **새 OUT_DIR**에서 돌립니다(같은 폴더에서는 아무것도 다시 돌지 않음).
- 서버: 포트 3000, 기본은 화면 없이(off-screen). 보려면 `--server-windowed --display :1`. 서버가 없거나 죽으면 하네스가 다시
  띄우고, 메모리가 16 GB를 넘으면 에피소드 사이에 재시작합니다(`--server-rss-limit-gb`). 실행이 끝나도 서버는 다음 세트·실행을 위해
  켜 둔 채로 남으니, 다 쓰면 `CarlaUE4-Linux-Shipping` 프로세스를 PID로 끕니다.
- **서버 크래시**: 패키지 서버(v3.3)는 실행 중 Signal 11로 죽는 일이 잦습니다(12-03 전체 실행 16회, 12-04 보행자 91개 재실행
  약 8회). 대부분 에피소드 사이라 결과에 영향이 없고 하네스가 다시 띄웁니다. 드물게 한 시나리오가 ego 스폰 순간마다 서버를
  죽입니다. 하네스가 서버를 다시 띄워 2번까지 재시도하고, 보통 그 안에 통과합니다(12-04 P06 left cross ttc 2.5: 2번 실패 후
  통과). 3번 모두 실패해 SIM_ERROR로 남으면(12-03 Bmat A p=0) 그 config만 `--only`로 새 OUT_DIR에서 다시 돌립니다.
  `follow_spectator`(기본값 끔)를 꺼도 생기므로 원인은 아직 모릅니다.
- ROS: `run_detached.sh`가 `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=${SNU_TAXI_EVAL_DOMAIN:-77}`로 띄웁니다. 같은 컴퓨터에서
  다른 ROS 스택이 77을 쓰고 있으면 `export SNU_TAXI_EVAL_DOMAIN=79`처럼 바꿉니다.
- 한 세트만 직접 띄울 때(`run_all.sh`가 하는 일):
  ```bash
  harness/run_detached.sh results/x/junction/launcher.log --configs configs/jct_v33_v7.csv --set jct_v33 \
    --phase full --out results/x/junction --scenario-dir scenarios/junction --arms P9 --port 3000 \
    --deadline 2026-12-31T00:00
  ```
  `run_detached.sh`는 ROS·워크스페이스를 source하고 `run_batch.py`를 백그라운드로 띄운 뒤 PID를 출력합니다.
  멈출 때는 그 PID에 `kill`(SIGINT/SIGTERM이면 지금 에피소드를 정리하고 끝남).

### 4. 결과 보기

```bash
python3 harness/review_episodes.py results/p9_full_20261210 --ref reference/sampling_A0v2_20261204.csv
```

- 출력: arm별 공식 SUCCESS(`EXCLUDED`·`LOOP` 제외)와 세트별 실패 라벨, sampling 기준 결과와 라벨이 다른 config 목록,
  박스 접촉 표시(`flag`, 영상 확인 대상). 표는 `OUT_DIR/episodes_reviewed.csv`.
- 에피소드 폴더 `OUT_DIR/<set>/<config_id>__<arm>__r0/`: `video*.mp4`(아래 구도), `events.json`(판정 이유), `trace.csv`
  (틱마다 ego·가까운 물체), `launch.log`(스택 로그 — PlanT가 안 움직이면 여기부터), `meta.json`.
- 영상을 보고 라벨을 바꿀 때는 `OUT_DIR/manual_labels.csv`(`config_id,arm,label,note`, arm 비우면 모든 arm)에 적고 다시
  `review_episodes.py`를 돌립니다. 보행자가 ego 옆으로 걸어 들어와 닿은 경우는 `EXCLUDED`(위 "통계 전 검토").
- `--ref reference/final_20261207.csv`: 최종 세트의 두 arm과 arm별로 비교합니다(위 "최종 결과 재현"). `--ref-judge`는 판정기 라벨끼리 비교합니다.
  arm이 하나인 기준표(`reference/sampling_A0v2_20261204.csv`, 세트 v2의 sampling 205행)는 arm과 관계없이 config로 맞춰 비교합니다.
  자기 실행을 기준으로 남기려면 `--write-ref reference/<이름>.csv`.
- 성공률 CI·승차감 표: `harness/episode_metrics.py` → `harness/final_tally.py`(위 "최종 결과 재현").
- 표 집계(McNemar 등): `python3 harness/aggregate.py OUT_DIR/<set>`.
- 타임아웃 기준을 바꿨을 때 재판정: `harness/rejudge_timeouts.py`.

### 영상 (`--record-video`)

에피소드마다 구도별 mp4(1280×720, 20 fps, 시뮬레이션 시간 기준)를 만듭니다. 카메라가 틱마다 찍어 실제 속도로 부드럽게
재생되고, 모든 구도가 같은 구간을 담습니다. 구도는 `--video-views`(기본 `chase,top,top_far`):

| 구도 | 파일 | 카메라 |
|---|---|---|
| `chase` | `video.mp4` | ego 뒤 7.5 m, 위 5 m, spring arm(`--video-back/-up/-pitch`) |
| `top` | `video_top.mp4` | 34 m 위에서 수직으로, 진행 방향이 화면 오른쪽(도로 약 48 m) |
| `top_far` | `video_top_far.mp4` | 60 m 위에서 수직으로(도로 약 84 m) |

에피소드당 약 200 MB(구도당 약 65 MB, 크기 `--video-size`), 205개면 약 40 GB입니다. H.264라 VS Code에서는 재생되지 않고,
Ubuntu 기본 플레이어는 `gstreamer1.0-libav`가 필요합니다(`ffplay`는 바로 됨).

### 맵 OpenDRIVE

패키지에는 xodr 파일이 따로 없습니다. `run_batch.py`는 `SNU_TAXI_XODR` → CARLA 에디터 소스 트리 → 레포 캐시
(`.cache/snu_eng_upper.xodr`, git 제외) 순으로 찾고, 없으면 서버에서 `to_opendrive()`로 받아 캐시에 둡니다(에디터 파일과
바이트 단위 동일, sha256 `cac0dcc…`, 시나리오 YAML의 `xodr_sha256`과 같아야 함).

## 폴더

```
configs/     세트별 설정 CSV(+ sha256). config_id, scenario_id, params_json, scenario_sha256
scenarios/   종류별 시나리오 YAML, parked/ 주차 배치 CSV, routes/, figs/, README
harness/     run_all.sh(세트 연속 실행), run_detached.sh / run_batch.py(에피소드 실행), arms.yaml(플래너 arm),
             run_eval.sh / eval_report.py(한 명령 실행, versions.md·result.md),
             review_episodes.py(공식 집계·비교), episode_metrics.py / final_tally.py(승차감·최종 표), check_run.py(장면 점검),
             director.py(액터), judge_rules.py(판정), scenario_geom.py(맵 기하),
             build_*.py / make_configs_jct_v33.py(시나리오·설정 생성), draw_overview_*.py(그림), tests/
reference/   기준 결과: final_20261207*.csv(최종 세트, 두 arm), sampling_A0v2_20261204.csv(세트 v2), plus_v1_A0v2_20261205.csv(번외)
media/       대표 영상 2개(README 위)
```

- 생성 스크립트는 기록용입니다. 횡단보도 좌표 등 맵 제작 자산(`~/Downloads/carla_assets`)과 이전 eval 트리를 읽으므로 그대로는
  다시 돌지 않을 수 있습니다. 실행에는 YAML·CSV만 필요합니다.
- 맵 기하는 xodr(위 "맵 OpenDRIVE" 순서로 찾음)과 offline map에서 읽습니다(`scenario_geom.py`).
  `check_scenarios.py`는 서버에 접속하지 않으므로, 에디터 트리가 없으면 `run_batch.py`를 한 번 돌려 캐시를 만든 뒤 씁니다.
