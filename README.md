# 배송·순찰 로봇 (AgileX Ranger Mini 3.0)

건물에서 건물까지 보도로 물건을 나르는 로봇. **실차가 오기 전에 자율주행 전체를 Gazebo에서 먼저 검증한다.**

충남대학교 자율운항시스템공학과 AI 필드 로보틱스 연구실 (AFRL)

[![혼합 시나리오 주행](docs/img/preview.jpg)](media/demo.mp4)

왼쪽은 Gazebo, 오른쪽은 같은 시각의 RViz. 그림을 누르면 영상으로 이동 ([전체 영상](media/demo.mp4))

## 한눈에 보는 결과

| 단계 | 결과 | 비교 기준 |
|---|---|---|
| 실시간 SLAM (FAST-LIO2, 사전 지도 없음) | 기본 코스 24회 평균 오차 **2.8 cm**, 최대 8.3 cm | Gazebo 정답 위치 |
| 달리면서 만든 지도 | 건물 벽 오차 평균 5.0 cm | 실제 벽면 |
| 충남대 코스 700 m | 3회 중 **3회 완주**, 위치 오차 평균 37 cm, 최대 93 cm | Gazebo 정답 위치 |
| 기본 코스 자율주행 | 24회 중 **24회 도착**, 로봇이 낸 충돌 **0회**, 총 1.9 km | 목표 95 % 완주, 충돌 0회 |

모두 시뮬레이션 결과다. 가상 센서는 실제보다 깨끗하므로 실차 성능으로 읽으면 안 된다.

## 알고리즘 구조

![알고리즘 다이어그램](docs/img/diagram.png)

```mermaid
flowchart LR
  L[Mid-360 라이다 + IMU] --> F[FAST-LIO2 실시간 SLAM] --> O[위치 인식]
  G0[GNSS] -. 감시 .-> O
  F --> M[실시간 3D 지도]
  L --> S[장애물 스캔 융합<br>경사 대응]
  D[D456 뎁스] --> S --> C[비용 지도]
  S --> T[움직임 추적·예측] --> C
  L --> V[움직이는 차 감지] --> G
  R[공개 지도의 보도 경로] --> P[Smac 구간 경로]
  O --> P
  C --> P --> X[MPPI 지역 경로] --> G[횡단 판단: 차·신호] --> K[Collision Monitor] --> W[4륜 조향]
  subgraph 추가 예정
    A1[보행자 인식] -.-> T
    A2[신호등 인식] -.-> G
    A3[보도 분할] -.-> C
  end
```

- 추가할 알고리즘의 우선순위와 근거 문헌: [docs/algorithms.md](docs/algorithms.md)
- 배송 로봇 문헌 264편 정리: [docs/literature.md](docs/literature.md)

## 단계별 결과

### 1. 미리 만든 지도를 쓰지 않는다

| 쓰는 것 | 쓰지 않는 것 |
|---|---|
| 시작 위치와 방향, 목적지 | 미리 만든 라이다 지도 |
| 공개 지도의 보도 경로와 폭 (휴대폰 길 안내 수준) | 건물·나무·사람·차의 위치 정보 |

- 로봇은 달리면서 FAST-LIO2로 위치를 추정하고 3D 지도를 쌓음. 장애물은 모두 실시간 센서로 찾음
- 지도를 저장해 두고 맞추는 방식(NDT)도 코드에 남겨 둠: `mapless:=false`

![SLAM 결과](docs/img/slam_map.png)

### 2. 위치 인식 방식 비교

![위치 인식 비교](docs/img/loc_path.png)

| 방식 | 평균 오차 | 최대 오차 |
|---|---|---|
| GNSS 단독 | 2.15 m | 3.52 m |
| 바퀴 + IMU | 2.07 m | 4.77 m |
| EKF (GNSS + IMU + 바퀴) | 2.11 m | 3.06 m |
| **FAST-LIO2 실시간 SLAM** | 0.03 m | 0.06 m |

- 폭 3.2 m 보도에서 GNSS 단독으로는 보도 안에 있는지 알 수 없음 → **실시간 SLAM을 기본으로, GNSS는 크게 어긋났는지 감시하는 용도로만 사용**
- GNSS 오차는 가정값(느리게 변하는 1.5 m + 흔들림 0.3 m). RTK는 시험하지 않음

### 3. 자율주행 시나리오

![주행 궤적](docs/img/paths.png)

| 시나리오 | 도착 | 충돌 | 평균 시간 | 평균 거리 | 움직이는 동안 최소 간격 |
|---|---|---|---|---|---|
| 빈 길 | 3/3 | 0 | 86 s | 76 m | - |
| 서 있는 사람·적치물 | 3/3 | 0 | 116 s | 78 m | 사람 0.78 m / 물체 0.68 m |
| 마주 오는 사람 5명, 느린 사람 추월 | 3/3 | 0 | 106 s | 77 m | 사람 0.37 m |
| 옆에서 가로지르는 사람 7명 | 3/3 | 0 | 97 s | 77 m | 사람 1.51 m |
| 보도 폐쇄 → 다른 횡단보도로 우회 | 3/3 | 0 | 144 s | 105 m | 물체 6.38 m |
| 사람 4명이 길을 막았다가 비킴 | 3/3 | 0 | 119 s | 77 m | 사람 4.34 m |
| 보행 신호 + 지나가는 차 4대 | 3/3 | 0 | 100 s | 77 m | 사람 0.89 m / 차 5.2 m |
| 정지·대향·횡단 혼합 | 3/3 | 0 | 113 s | 78 m | 사람 0.52 m / 물체 0.33 m |

영상: [혼합 시나리오](media/demo.mp4), [신호 횡단보도](media/signal.mp4)

- 시나리오마다 사람과 물건의 위치, 만나는 시각을 바꿔 3번씩 실행
- **모형 보행자는 로봇을 전혀 피하지 않음.** 멈춰 선 로봇에 사람이 와서 닿은 경우 3회는 로봇 충돌로 세지 않고 따로 적음

### 4. 충남대 실제 배치 코스 (공과대학 3호관 → 중앙도서관, 702 m)

![충남대 월드](docs/img/cnu_views.jpg)

[![충남대 주행 영상](docs/img/cnu_preview.jpg)](media/cnu.mp4)

영상: [60초 요약](media/cnu_highlight.mp4), [출발부터 도착까지 8배속](media/cnu.mp4)

| 항목 | 결과 |
|---|---|
| 실시간 SLAM 위치 오차 | 평균 37 cm, 최대 93 cm |
| 자율주행 | 3번 중 3번 완주, 평균 15.4분, 로봇이 낸 충돌 0번 |
| 움직이는 동안 사람과 최소 간격 | 0.40 m |
| 멈춰 선 로봇에 사람이 와서 닿음 | 1번 (모형 보행자는 피하지 않음) |
| 움직이는 차와 최소 간격 | 1.35 m |
| 차도 침범 (횡단보도 제외, 차체 모서리 기준) | 0.0 m |

- **보도와 횡단보도로 이동.** 차도와 그 가장자리 0.5 m는 지도에서 막힌 곳으로 처리하고, 침범 거리를 매번 자동으로 잼
- 공대 3호관 앞 골목(약 80 m)은 보도 없이 차와 사람이 함께 다니는 길. 건물 쪽 가장자리로만 0.6 m/s로 가고, 차가 다가오면 멈춰서 먼저 보냄
- 한 번에 사람 28명, 적치물 6개, 움직이는 차 최대 15대. 차는 큰길을 지나거나 옆길로 꺾으며 보도를 가로지름
- 로봇은 찻길을 건너기 전에 라이다로 차를 찾고, 건너는 동안 가까이 올 것 같으면 기다림

- 건물 36동의 윤곽과 길: OpenStreetMap. 언덕(약 20 m): 공개 고도 자료를 다듬은 값
- 외관은 사진을 보고 새로 그린 것. 도서관 외에는 벽 색과 층수 일부가 추정. **턱과 계단 높이는 없음**

## 직접 실행

환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, 외장 그래픽 카드 (WSL2 + RTX 4070 SUPER에서 확인)

```bash
bash setup.sh          # 처음 한 번. 외부 저장소와 모델을 내려받고 빌드
bash run.sh mixed 1    # 기본 코스 자율주행. 시나리오 이름과 번호
bash run.sh cnu 1      # 충남대: 공과대학 3호관 → 중앙도서관 (약 20분)
```

시나리오: `clear` `static` `oncoming` `crossing` `blocked` `wait` `signal` `mixed` `sandwich`

결과는 `~/ranger_delivery_ws/results/<시나리오>_<번호>/result.json` 에 저장된다.

## 알고리즘 바꿔 끼우기

| 바꿀 것 | 지켜야 할 토픽 |
|---|---|
| SLAM·주행거리 | `/Odometry`, `/cloud_registered` |
| 위치 인식 | TF `map → odom`, `/localization` |
| 보행자 인식 | `/perception/people` (PoseArray, 지금은 움직이는 물체 전부) |
| 차량 인식 | `/perception/vehicles` (JSON: 위치와 속도) |
| 신호등 인식 | `/traffic_light` (`{"state": "green", "remain": 12.0}`) |
| 지역 경로 | `/cmd_vel_nav` |

## 폴더

| 폴더 | 내용 |
|---|---|
| `src/ranger_delivery_nav` | 위치 인식, 장애물 융합, 움직임 예측, 횡단보도 판단, Nav2 설정, 캠퍼스 월드, 시나리오·평가 |
| `src/ranger_mini_sim` | Ranger Mini 3.0 + 저가형 상부 모델, 4륜 조향 변환 |
| `src/livox_ros_driver2` | 라이다 메시지 정의만 |
| `cad` | 저가형·상용형 상부 설계 초안 (STEP) |
| `results` | 주행별 result.json |
| `docs` | 알고리즘 검토, 문헌 정리 |

## 한계

- 완만한 언덕까지만 시험. 턱, 계단, 비, 야간, 자전거는 아직 없음
- 신호등 색은 시뮬레이터가 알려 줌. 카메라 인식은 다음 단계
- 보도 폭은 공개 지도의 선에 3.4 m를 가정한 값. 카메라로 보도를 직접 알아보지는 못함
- 차가 안 멈추고 아주 빨리 오면(라이다로 약 50 m까지 봄) 건너는 도중에 만날 수 있음
- 라이다는 1 m 높이에 5° 기울여 달았음. 처음의 15°로는 **뒤에서 와서 우회전하는 차를 못 봐** 45 cm까지 가까워진 적이 있음
- 가까운 옆의 낮은 물체(0.5 m 이하)는 잘 못 봄. 앞쪽만 깊이 카메라가 보완
- 느린 사람과 마주 오는 사람이 동시에 양쪽을 막는 상황(`sandwich`)에서는 피할 자리가 없어 멈추는 것이 최선
- 정지·감속 기능은 소프트웨어일 뿐 안전 인증 장치가 아님. 실차에는 별도 비상정지와 안전 라이다가 필요

## 라이선스와 출처

- 지도 자료: © OpenStreetMap contributors ([ODbL](https://www.openstreetmap.org/copyright)), 고도: [Mapzen/AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/)
- 이 저장소의 코드: [MIT](LICENSE)
- 설치할 때 내려받는 것 (이 저장소에 포함하지 않음): [FAST_LIO](https://github.com/hku-mars/FAST_LIO) (GPL-2.0), [livox_gz_sim](https://github.com/mathaimp/livox_gz_sim) (MIT), [Nav2](https://github.com/ros-navigation/navigation2), [AgileX 차체 형상](https://github.com/agilexrobotics/ugv_gazebo_sim) (사용 조건이 분명하지 않아 제외), [보행자 모델](https://app.gazebosim.org/Mingfei/fuel/models/actor) (Mingfei, CC BY 4.0)
- 공개 자료를 고쳐 쓴 파일: `config/fastlio_mid360.yaml` (FAST_LIO 설정, GPL-2.0), `config/nav2.yaml` (Nav2 기본 설정, Apache-2.0), `src/livox_ros_driver2`의 메시지 정의 ([Livox](https://github.com/Livox-SDK/livox_ros_driver2), MIT)
- 영상과 화면에는 위 차체 형상과 보행자 모델이 나옴
