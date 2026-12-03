# snu_taxi_eval — SNU 택시 최종 검증 시나리오

서울대 공대 윗길 맵(CARLA 0.9.16, 맵 v3.3)에서 로컬 플래너(sampling, PlanT)를 같은 조건으로 돌리는 폐루프 검증 세트와
실행 도구입니다. 시나리오는 5종류, 205개 설정입니다(12-03 기준).

| 종류 | 폴더 | 설정 파일 | 개수 | 내용 |
|---|---|---|---|---|
| 교차로 | [scenarios/junction](scenarios/junction) | `configs/jct_v33_v7.csv` | 36 | J17·J54(합류), J67·J74(좌회전, 교차): 통과 / 측면 차량 dt·속도 / 선행차 정지 |
| 횡단보도·무단횡단 | [scenarios/pedestrian](scenarios/pedestrian) | `configs/ped_v33_v2.csv` | 85 | 횡단보도 6곳 + 무단횡단 1곳, 걷기·뛰기·멈칫·중간 정지·대기·3명 동시 |
| 교차로 횡단보도 | [scenarios/junction_pedestrian](scenarios/junction_pedestrian) | `configs/jp_v33_v1.csv` | 6 | 대향차 3대가 지나간 뒤 기다리던 보행자가 건넘 |
| 버스 정류장 | [scenarios/bus_stop](scenarios/bus_stop) | `configs/bus_v33_v2.csv` | 49 | 정류장 3곳: 베이 정차 / 차선 정차 / 대향차(주차 있음·없음) / 버스 출발 / 갓길 주차 / ego 정류장 출발 |
| 직선·경사 | [scenarios/straight](scenarios/straight) | `configs/straight_v33_v3.csv` | 29 | 6구간(−25 % ~ +19 %) + 한 바퀴: 중앙선 침범 / 급정거 / 정지 선행차 |

종류마다 폴더에 README와 전체 지도 overview(`figs/overview_*.png`), 시나리오별 배치도(`figs/<id>.png`)가 있습니다.

<p>
<img src="scenarios/junction/figs/overview_jct.png" width="19%">
<img src="scenarios/pedestrian/figs/overview_ped.png" width="19%">
<img src="scenarios/junction_pedestrian/figs/overview_jp.png" width="19%">
<img src="scenarios/bus_stop/figs/overview_bus.png" width="19%">
<img src="scenarios/straight/figs/overview_straight.png" width="19%">
</p>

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
- 지도 보정: CARLA가 차선을 찾지 못하는 곳(J74 출구의 Parking 차선, road 7의 0.2 m 틈)은 판정에서 도로로 봅니다
  (`harness/judge_map_fixes.yaml`). 스택·플래너는 이 파일을 읽지 않습니다.

## 플래너 연동

두 플래너 모두 같은 입력(localization odometry, route_planner 중심 경로, `/perception/objects`, 목표)을 받고 같은
`PlannerCommand`를 내므로, 실행 때 `planner:=` 인자만 바뀝니다. arm 정의: `harness/arms.yaml`.

### Sampling planner — arm `A0v2` (`planner:=sampling`, 패키지 `snu_taxi_sampling_planner`)

세트 v2 기준 버전: `snu_taxi_sampling_planner` main `a8a173f`(PR #1, 12-03).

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
| 보행자 | 앞질러 가지 않음(escape·evade 제외). 도로(횡단보도 포함) 위, 앞 범퍼 앞 30 m 안의 보행자가 ego 통로(차폭/2 + 0.5 m)에 들어오는 시각이 ego가 그 선을 빠져나가는 시각 + 0.5 s보다 이르고 3 m/s²로 그 앞에 설 수 있으면 10 km/h 이하 + 7 m 앞 정지. 보행자 접근 속도는 최소 1.25 m/s로 봄. 보도 위면 충돌 검사만. 횡단보도 위치는 쓰지 않음 |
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

## 준비

이 레포 외에 필요한 것은 CARLA v3.3 서버 패키지 하나입니다. 하네스가 쓰는 `carla` 파이썬 패키지도 그 안에 들어 있습니다.

1. 워크스페이스: `term_project/src/` 아래에 이 레포와 스택 레포들을 두고 빌드합니다(ROS 2 Humble, Python 3.10).
2. 서버: `snu_upper_eng_v3.3.tar.gz`를 풀고, `CarlaUE4.sh`가 있는 `LinuxNoEditor` 폴더를 지정합니다.
   ```bash
   export SNU_TAXI_CARLA_DIR=/path/to/LinuxNoEditor      # 또는 실행 때 --server-dir
   ```
3. 파이썬 패키지: 서버와 같은 빌드의 `carla` wheel과 하네스 의존성을 설치합니다.
   ```bash
   pip install --user "$SNU_TAXI_CARLA_DIR"/PythonAPI/carla/dist/carla-0.9.16-cp310-cp310-linux_x86_64.whl
   pip install --user networkx numpy pyyaml pillow
   sudo apt install ffmpeg                                # --record-video를 쓸 때만
   ```
4. 맵 OpenDRIVE는 따로 받을 필요가 없습니다. 첫 실행 때 `run_batch.py`가 서버에서 받아 `.cache/`에 둡니다(아래 실행 참고).

## 실행

ROS 2 Humble 워크스페이스(`term_project`)의 `src/` 아래에 두고 스택을 빌드한 상태에서 실행합니다.

```bash
# 한 세트 (서버를 창으로 띄우고 ego를 따라가는 화면)
harness/run_detached.sh results/junction/launcher.log \
  --configs configs/jct_v33_v7.csv --set jct_v33 --phase full --out results/junction \
  --arms A0v2 --scenario-dir scenarios/junction \
  --server-windowed --display :1 --port 3000 --deadline 2026-12-05T09:00 \
  --set-arg follow_spectator=true
```

- `run_detached.sh`는 ROS·워크스페이스를 source하고 `ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`로 `run_batch.py`를 백그라운드에서 띄웁니다.
  `/tmp`에서 실행하므로 로그 파일과 상대 경로 인자는 스크립트가 절대 경로로 바꿉니다(레포 폴더에서 위처럼 실행).
- CARLA 서버: 패키지 v3.3(`CarlaUE4.sh`가 있는 `LinuxNoEditor` 폴더)을 `--server-dir` 또는 환경 변수
  `SNU_TAXI_CARLA_DIR`로 지정합니다. 서버가 없거나 죽으면 다시 띄웁니다. 이어 하기 가능(`episodes.csv`에 있는 설정은 건너뜀).
- 맵 OpenDRIVE: 패키지에는 xodr 파일이 따로 없습니다. `run_batch.py`는 `SNU_TAXI_XODR` → CARLA 에디터 소스 트리 →
  레포 캐시(`.cache/snu_eng_upper.xodr`, git 제외) 순으로 찾고, 없으면 서버에서 `to_opendrive()`로 받아 캐시에 둡니다
  (에디터 파일과 바이트 단위 동일, sha256 `cac0dcc…`, 시나리오 YAML의 `xodr_sha256`과 같아야 함).
- 결과(`results/`, git 제외): `episodes.csv`(라벨·시간·지표)와 에피소드 폴더(`events.json`, `trace.csv`, `launch.log`, `meta.json`, CARLA `recording.log`).
- 타임아웃 기준을 바꿨을 때 재판정: `harness/rejudge_timeouts.py`.
- 영상: `--record-video`를 붙이면 에피소드마다 구도별 mp4(1280×720, 20 fps, 시뮬레이션 시간 기준)를 만듭니다. 카메라가 틱마다 찍어
  실제 속도로 부드럽게 재생되고, 모든 구도가 같은 구간을 담습니다. 구도는 `--video-views`(기본 `chase,top,top_far`):

  | 구도 | 파일 | 카메라 |
  |---|---|---|
  | `chase` | `video.mp4` | ego 뒤 7.5 m, 위 5 m, spring arm(`--video-back/-up/-pitch`) |
  | `top` | `video_top.mp4` | 34 m 위에서 수직으로, 진행 방향이 화면 오른쪽(도로 약 48 m) |
  | `top_far` | `video_top_far.mp4` | 60 m 위에서 수직으로(도로 약 84 m) |

  에피소드당 약 200 MB(구도당 약 65 MB, 크기 `--video-size`). H.264라 VS Code에서는 재생되지 않고, Ubuntu 기본
  플레이어는 `gstreamer1.0-libav`가 필요합니다(`ffplay`는 바로 됨).

## 폴더

```
configs/     세트별 설정 CSV(+ sha256). config_id, scenario_id, params_json, scenario_sha256
scenarios/   종류별 시나리오 YAML, parked/ 주차 배치 CSV, routes/, figs/, README
harness/     run_batch.py(에피소드 실행), director.py(액터), judge_rules.py(판정), scenario_geom.py(맵 기하),
             build_*.py / make_configs_jct_v33.py(시나리오·설정 생성), draw_overview_*.py(그림), tests/
```

- 생성 스크립트는 기록용입니다. 횡단보도 좌표 등 맵 제작 자산(`~/Downloads/carla_assets`)과 이전 eval 트리를 읽으므로 그대로는
  다시 돌지 않을 수 있습니다. 실행에는 YAML·CSV만 필요합니다.
- 맵 기하는 xodr(위 "맵 OpenDRIVE" 순서로 찾음)과 offline map에서 읽습니다(`scenario_geom.py`).
  `check_scenarios.py`는 서버에 접속하지 않으므로, 에디터 트리가 없으면 `run_batch.py`를 한 번 돌려 캐시를 만든 뒤 씁니다.
