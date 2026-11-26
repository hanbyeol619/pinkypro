# HotPinky-119 🚒

핑크 로봇(PinkyPro) 2대가 협업하는 화재 대응 시스템.
🔍 **pinky1** 이 맵을 탐사하며 불난 지점을 찾아 표시하면, 🚒 **pinky2** 가 그 지점으로 출동해서 불을 끈다.

FastAPI 관제 서버 + ROS2 Jazzy + Streamlit 대시보드. 학습하면서 단계별로 만드는 중.

```
 ┌─────────────── PC (Ubuntu 24.04, ROS2 Jazzy) ───────────────┐
 │  Streamlit 대시보드 :8501  ──HTTP──▶  FastAPI 서버 :8000       │
 │                                        │  ROS2 노드 (로봇마다)    │
 └────────────────────────────────────────┼────────────────────┘
        Wi-Fi (같은 공유기)  ROS2 · HTTP · Jupyter │   블루투스 (처음 설정만)
          ┌───────────────────────────────┴──────────────┐
     pinky1 (도메인 3)                               pinky2 (도메인 0)
     bringup · 라이다 · 카메라 :5000 · Jupyter :8888    (같음)
```

## 할 수 있는 것

| 기능 | 위치 | 방식 |
|---|---|---|
| 로봇 연결 확인 (ping · ROS 토픽) | 사이드바 📡 로봇 연결 | `ping`, 토픽 발행자 수 |
| Wi-Fi · ROS 도메인 설정, 카메라 켜기 | 🛠 로봇 관제 탭 | 블루투스 (Pinky Studio 와 같은 프로토콜) |
| bringup 시작 / 정지 | 🛠 로봇 관제 탭 | 핑키 Jupyter 터미널 원격 실행 |
| 카메라 영상 | 로봇 탭 | 핑키 카메라 스트리머 (`:5000/stream`) 또는 ROS `/camera/image_raw` |
| 🧠 YOLO 감지: 🔥 화재 (fire) · 🆘 요구조자 (Emergency / Normal) · 🤖 핑키프로 (pinky) | 로봇 탭 (카메라 아래 토글) | 감지 서버 `:8001` 이 모델 3개로 카메라 영상에 박스를 그려서 보냄 (핑키프로는 분홍 박스) |
| 📸 스크린샷 저장 | 로봇 탭 (카메라 아래) | 카메라 + 위치 · 배터리 글자 → `data/screenshots/` |
| 라이다 (20 cm 간격, 최대 1 m) | 로봇 탭 | ROS `/scan` |
| 🗺 지도 만들기 (SLAM 시작/정지, 실시간 지도, 저장) | 로봇 탭 (라이다 아래) | 핑키에서 `slam_toolbox`, 서버가 `/map` · `/tf` 구독 → `data/maps/<이름>.pgm · .yaml` |
| 상태 카드 (연결 · 배터리 · 위치) | 로봇 탭, 🏠 전체 탭 | ROS `/odom`, `/battery/percent` |
| 🎮 수동 조작 (On/Off, 방향 패드, 방향키) | 로봇 탭 | ROS `/cmd_vel` |
| 🔔 부저 (🎵 캐논, 🚨 사이렌 + LED 빨강/파랑) | 로봇 탭 | 핑키에서 `pinkylib` 스크립트 실행 |
| 🔥 화재 지점 보고 · 목록 | 사이드바, 각 탭 | FastAPI 메모리 저장 |
| 📍 자동 발견 보고 (pinky1: 🔥 화재 · 🆘 요구조자 → 지도) | pinky1 카메라 아래 토글 (기본 On) | 감지 서버가 3장 연속 보이면 `POST /robots/pinky1/sightings` → 관제 서버가 로봇 위치 + 라이다 거리로 지도 좌표 계산 |
| 🚒 출동 (pinky2: 가까운 곳부터 반시계 → 확인 · 음성 + 사이렌 · LED) | 🏠 전체 탭 · pinky2 지도 아래 **🚒 출동** | Nav2 포인트 이동, 도착하면 pinky2 카메라 YOLO 로 확인 → 노트북 스피커 안내 음성 (`app/voice/*.mp3`) |

## 설치 (처음 한 번)

```bash
# ROS2 통신: 서버가 CycloneDDS 로 도메인마다 핑키 IP 를 직접 찾아감 (학원 Wi-Fi 가 멀티캐스트를 막음)
sudo apt install ros-jazzy-rmw-cyclonedds-cpp

# 서버 venv: 시스템의 rclpy · cv_bridge · OpenCV 를 같이 쓰려고 --system-site-packages
cd ~/WorkPlace/HotPinky-119
python3 -m venv --system-site-packages .venv
.venv/bin/pip install fastapi uvicorn bleak websockets   # bleak: 블루투스 설정, websockets: 핑키 Jupyter 터미널

# 대시보드 venv: 서버와 따로 (streamlit 이 numpy 2.x 를 설치해서 cv_bridge 와 충돌)
cd dashboard
python3 -m venv .venv && .venv/bin/pip install streamlit requests streamlit-image-coordinates

# 감지 서버 venv: YOLO (ultralytics). ROS · 대시보드와 따로 (numpy · OpenCV 버전 충돌 방지)
cd ../detector
python3 -m venv .venv
.venv/bin/pip install --no-cache-dir torch torchvision --index-url https://download.pytorch.org/whl/cpu   # CPU 판 (GPU 판보다 훨씬 작음)
.venv/bin/pip install --no-cache-dir ultralytics fastapi uvicorn requests
```

## 실행

### 한 번에 켜기 (추천): `start_all.sh`

```bash
./start_all.sh 192.168.204.61 192.168.204.63   # pinky1 IP, pinky2 IP (생략하면 data/robot_setup.json 의 저장값)
./start_all.sh 192.168.204.61 192.168.204.63 --no-bringup   # 로봇 bringup 은 켜지 않고 확인만
./start_all.sh --no-yolo                        # 감지 서버(:8001) 없이
```

- 관제 서버(:8000) → 감지 서버(:8001) → 대시보드(:8501) 를 순서대로 켜고, 로봇 2대의 응답 · bringup · `/scan` · `/odom` 을 확인해 🟢/🟡/🔴 로 알려 줌
- 로그는 한 화면에 `[서버]` `[대시]` `[감지]` `[로봇]` 꼬리표로 구분. **Ctrl+C** 한 번에 모두 꺼짐 (로봇 bringup 은 켜진 채로 둠)
- ⚠️ bringup 이 꺼져 있으면 **자동으로 켬 = 바퀴 모터가 켜짐**. 로봇을 바닥 안전한 곳에 두거나 `--no-bringup` 사용
- 켜 둔 동안 프로그램이 죽거나 로봇 연결이 끊기/돌아오면 알려 줌

### 🧪 시뮬레이션 (MuJoCo): 로봇 없이 연습

```bash
./start_all.sh --sim              # MuJoCo 로봇 2대 + 관제 서버 · 감지 서버 · 대시보드
./start_all.sh --sim --no-viewer  # MuJoCo 창 없이 (카메라 · 라이다는 그대로)
sim/start_sim.sh                  # 시뮬레이터만 따로 켜기 (서버는 PINKY_SIM=1 로 직접)
```

- 공식 `pinky_pro` 의 `pinky_mujoco` 브리지를 그대로 씀 → 실물과 같은 `/scan` · `/odom` · `/cmd_vel` · `/camera/image_raw`
- 로봇마다 세계가 하나씩 (pinky1 = 도메인 3, pinky2 = 도메인 0). 경기장 · 촛불은 같지만 **두 로봇은 서로 안 보임**
- 경기장: `sim/worlds/hotpinky_arena.world.in` (실제 경기장을 닮은 2.2 m × 1.9 m 미로). 촛불 · 시작 위치: `sim/make_world.py` 의 `CANDLES` · `SPAWN`
- 촛불: 실제 pinky1 카메라로 찍은 촛불 사진(`sim/textures/candle.png`)을 상자 모양 판 4장에 붙임 → **화재 YOLO 가 0.5~1 m 정면에서 0.8~0.9 로 감지**
- 서버는 `PINKY_SIM=1` 이면 로봇 IP 를 `127.0.0.1` 로 보고 실물 카메라 설정을 무시함 (`data/robot_setup.json` 은 건드리지 않음)
- 시뮬레이션에서 안 되는 것: bringup · SLAM 버튼 (핑키 Jupyter 로 실행하는 기능), 배터리, 부저
- 처음 한 번: `pip install --user --break-system-packages "mujoco==3.6.0" "trimesh>=4,<5" "pycollada>=0.9,<1"` + `~/pinky_pro` 빌드

### 하나씩 켜기

```bash
# 터미널 1: 서버
cd ~/WorkPlace/HotPinky-119
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
uvicorn app.main:app --reload --reload-dir app --timeout-graceful-shutdown 2

# 터미널 2: 대시보드
cd ~/WorkPlace/HotPinky-119/dashboard && source .venv/bin/activate
streamlit run app.py          # → http://localhost:8501

# 터미널 3: 화재 · 요구조자 감지 서버 (대시보드에서 🧠 토글을 켤 때만 필요)
cd ~/WorkPlace/HotPinky-119/detector
.venv/bin/uvicorn detector:app --port 8001
```

- Swagger UI: http://127.0.0.1:8000/docs
- `--reload-dir app`: `app/` 가 바뀔 때만 서버 재시작 (대시보드 파일을 고쳐도 서버가 안 꺼짐)
- `--timeout-graceful-shutdown 2`: 영상 스트림이 열려 있어도 2초 안에 재시작
- 서버 주소가 다르면: `PINKY_API_URL=http://<서버IP>:8000 streamlit run app.py`
- 감지 서버: 요구조자 모델 `detector/models/emergency_v1.pt` (YOLOv8n, 클래스 `Emergency` · `Normal`) + 화재 모델 `detector/models/fire_v1.pt` (클래스 `fire`, 주황 박스). 바꾸려면 `YOLO_MODEL=<경로>` · `YOLO_FIRE_MODEL=<경로>` (화재 모델 파일이 없으면 요구조자 감지만), 신뢰도 기준은 `YOLO_CONF=0.5`. 아무도 안 보면 10초 뒤 감지를 멈춤
- 핑키프로 모델 `detector/models/pinky_v1.pt` (YOLOv8n, 클래스 `pinky`, 분홍 박스): 다른 핑키 로봇을 알아봄. 파일이 없으면 핑키 감지 없이 동작, 바꾸려면 `YOLO_PINKY_MODEL=<경로>` · `PINKY_LABELS=pinky`. 자동 발견 보고(화재 · 요구조자)에는 쓰지 않음 — 아래 [🤖 핑키프로 인식](#-핑키프로-인식) 참고
- 테마(핑크 · 폰트): `dashboard/.streamlit/config.toml`

## 실물 핑키 연결 순서

1. 핑키 전원을 켜고 PC 와 가까이 둔다. **Pinky Studio 는 끈다** (블루투스는 한 번에 하나만 연결됨).
2. 대시보드 **🛠 로봇 관제** → **🔍 핑키 검색** → 카드마다 블루투스 기기 선택 (pinky1 = `pinky_6391`, pinky2 = `pinky_4693`).
3. **🔄 상태 읽기** → Wi-Fi · IP · 도메인이 나오면 끝. 학원 Wi-Fi 가 아니면 **📶 Wi-Fi 설정** 에서 연결.
   읽은 값은 `data/robot_setup.json` 에 저장되고, 서버는 다음에 켤 때 이 IP · 도메인으로 접속한다.
4. 처음 IP · 도메인을 읽었거나 바꿨으면 **서버를 한 번 재시작** (도메인 · 피어는 서버가 켜질 때 정해짐).
5. **🚀 bringup ▶ 시작** → 사이드바 토픽이 ✅, 로봇 탭에 라이다 · 위치 · 배터리가 나온다.
6. 실물 카메라는 **📷 카메라 켜기** (핑키 카메라 스트리머). **핑키를 재부팅하면 카메라는 꺼진 채로 켜지므로 매번 다시 켠다.**
7. 화재 · 요구조자 감지를 쓰려면 감지 서버(`:8001`)를 켜고, 로봇 탭 카메라 아래 **🧠 YOLO 감지 (화재 · 요구조자)** 토글을 켠다.

> 가제보 시뮬레이션은 실물을 쓸 때 끈다. 같은 도메인(0)에서 가짜 `/scan` · 카메라를 보내 pinky2 데이터와 섞인다.

### 지도 만들기 (SLAM)

1. bringup 을 켠 상태에서 로봇 탭 **🗺 지도 만들기** → **▶ 시작**.
   지도의 원점 (0, 0) 은 **bringup 을 켠 자리** (slam_toolbox 는 처음에 지도를 odom 에 맞춤).
   **지금 자리를 원점으로** 를 체크하면 bringup 을 다시 켜서 지금 자리를 (0, 0) 으로 만든다 (약 20초).
2. **🎮 수동 조작** 으로 경기장을 천천히 한 바퀴 돈다. 지도는 1초마다 갱신.
3. 이름을 적고 **💾 지도 저장** → `data/maps/<이름>.pgm · .yaml` (Nav2 map_server 형식). SLAM 을 정지해도 마지막 지도는 저장 가능.
4. SLAM 설정은 `app/robot_files/slam_params.yaml` (핑키 기본값에서 한 칸 2 cm, 10 cm · 11° 마다 갱신, 최대 3 m 로 변경).

### 🚒 발견 → 출동 (18단계)

1. **pinky1**: SLAM 을 켜고 탐색(🤖 자율 탐색 또는 🎮 수동). 카메라에 🔥 화재 · 🆘 요구조자(Emergency) 가 3장 연속 보이면 지도에 자동으로 올라간다.
   - 위치 = pinky1 위치 + 박스 방향(카메라 시야각 `CAMERA_HFOV`=62°)으로 라이다 거리 (모르거나 1.2 m 보다 멀면 0.5 m).
   - 0.5 m 안의 같은 종류는 하나로 합친다. 지도 표시: 주황 ◆ = 화재, 빨강 ⊕ = 요구조자 (끝나면 회색).
2. 지도를 저장하고, **pinky2** 를 그 지도로 위치 추정 + Nav2 켜기 (같은 지도라 좌표가 같다).
   - 한 번에: 🏠 전체 탭 **🚀 임무 시작** (`POST /mission/start`) = 두 로봇 준비(위치 추정 · 라이다로 위치 잡기 · Nav2) → pinky1 순찰 → 홈 → pinky2 출동 → 홈. 준비만 하려면 **🧰 준비만** (`POST /robots/{id}/prepare`).
   - 순찰 지점은 "거기 서면 보이는 범위" 로 고른다 (경기장의 98% 가 보일 때까지 가장 많이 새로 보이는 곳부터). 홈으로 돌아가는 길에 본 것은 등록하지 않는다 (다가가서 확인한 것만).
   - 위치가 틀어졌거나 로봇을 손으로 옮겼으면 `POST /robots/{id}/relocalize`: 지금 라이다 스캔을 지도와 맞춰서 위치를 다시 잡는다 (멈춰 있을 때, 홈은 안 바뀜).
   - EKF(바퀴 + IMU → odom TF) 는 핑키 안에서 돈다. PC 에서 돌리면 TF 가 Wi-Fi 를 왕복하느라 0.1~0.8초 늦어서 도는 동안 위치 추정이 틀어진다.
3. **🚒 출동** → 발견 지점마다 pinky1 이 **그것을 본 자리 · 방향** 으로 간다 (물체 바로 위가 아니라 이미 지나간 빈 곳이라 안전하고, 도착하면 카메라가 그쪽을 본다).
   - 순서: 출동할 때 pinky2 위치를 기준으로 가장 가까운 곳 → 그다음부터 반시계 방향. 출동 중에 새로 발견된 곳도 순서 안에 끼어든다.
4. 도착하면 pinky2 카메라로 최대 6초 확인 → 노트북 스피커로
   - 🆘 "요구조자 발견! 조치하겠습니다." · 🔥 "화재상황 발견! 지금부터 화재 진압하겠습니다." (둘 다 보이면 사람 먼저)
   - 확인하면 노트북 음성 + pinky2 가 직접 표시 (🔥 사이렌 · 빨강/파랑 LED 10초, 🆘 딩동 · 초록 LED 6초) → 끝나고 3초 뒤 다음 포인트. 아무것도 안 보이면 바로 다음 (지점은 ❌ 실패).
   - 감지 서버가 꺼져 있으면 pinky1 이 본 종류를 믿고 말한다.
5. 바꿀 수 있는 값 (환경변수): `ACT_SECONDS=3`, `ACT_EFFECTS=1` (조치할 때 로봇 사이렌 · LED), `PATROL_VIEW=0.8` (순찰 지점을 고를 때 카메라가 알아보는 거리), `BATTERY_MIN=25` (이보다 낮으면 새 일을 시작 안 함), `CHECK_SECONDS=6`, `REPORT_MAX=1.2`, `CAMERA_HEIGHT=0.059`, `CAMERA_PITCH=0.142`, `PINKY_ULTRASONIC_TOPIC=/ultrasonic`, `AUTO_HOME=1` (할 일이 끝나면 홈으로, 홈 = 📍 시작 위치 또는 📌, data/homes.json) (관제 서버, 물체 거리 = 화면 가운데면 초음파, 아니면 카메라 박스 아랫변으로 계산한 바닥 거리) · `AUTO_REPORT_ROBOTS=pinky1`, `REPORT_STREAK=3`, `CAMERA_HFOV=62`, `PERSON_LABELS=Emergency` (감지 서버).
6. 음성 파일 다시 만들기: `.venv/bin/pip install gTTS && .venv/bin/python -m app.voice` (재생은 GStreamer `gst-launch-1.0`, 없으면 `spd-say`).

### 안전

- 수동 조작: **0.5초 안에 새 명령이 없으면 자동 정지** (핑키는 마지막 `/cmd_vel` 을 계속 따름). 속도 제한 ±0.2 m/s, ±1.5 rad/s. Off 하거나 서버가 꺼질 때도 정지.
- bringup 을 켜면 바퀴 모터도 켜진다. 배터리 20 % 미만이면 경고 (모터 초기화 때 꺼질 수 있음).

## API 요약

| 구분 | 엔드포인트 |
|---|---|
| 상태 | `GET /health`, `GET /robots`, `GET /robots/{id}`, `GET /robots/{id}/link` |
| 화재 · 요구조자 | `POST /fires` (`kind`: fire · person), `GET /fires`, `GET /fires/{fire_id}`, `DELETE /fires`, `POST /robots/{id}/sightings` |
| 포인트 · 출동 | `GET/POST/DELETE /robots/{id}/points`, `POST /robots/{id}/dispatch` |
| 카메라 · 라이다 | `GET /robots/{id}/camera` (MJPEG), `/camera.jpg`, `/lidar.jpg`, `POST /robots/{id}/screenshot` |
| 블루투스 설정 | `GET /setup/devices`, `GET /robots/{id}/setup`, `POST /robots/{id}/setup/{status, wifi-scan, wifi, domain, camera}` |
| bringup | `GET /robots/{id}/bringup`, `POST /robots/{id}/bringup/{start, stop}` |
| 수동 조작 | `GET/POST /robots/{id}/manual`, `POST /robots/{id}/cmd_vel`, `POST /robots/{id}/stop` |
| 부저 | `POST /robots/{id}/buzzer/{canon, siren, stop}` |
| SLAM 지도 | `GET /robots/{id}/slam`, `POST /robots/{id}/slam/{start, stop}` (`?reset_origin=true`: 지금 자리를 원점으로), `GET /robots/{id}/map.jpg`, `POST /robots/{id}/map/save`, `GET /maps` |

감지 서버 (`:8001`, `detector/detector.py`)

| 구분 | 엔드포인트 |
|---|---|
| 상태 | `GET /health` (모델 이름 · 클래스 · 신뢰도 기준) |
| 감지 | `GET /robots/{id}/stream` (박스를 그린 MJPEG), `GET /robots/{id}/detections` (감지 결과 JSON, `pinkies` = 보이는 핑키프로 박스들) |
| 자동 보고 | `POST /robots/{id}/report` `{"enabled": true}` |

## 폴더 구조

```
app/
  main.py            FastAPI 서버 (엔드포인트, 도메인 · CycloneDDS 설정, 로봇 설정 저장)
  models.py          요청 · 응답 데이터 모델 (Pydantic)
  ros_bridge.py      로봇마다 ROS2 노드: 카메라 · /scan · /odom · 배터리 구독, /cmd_vel 발행 (안전장치)
  ble_setup.py       블루투스로 핑키 설정 (Pinky Studio 프로토콜을 bleak 으로 이식)
  robot_shell.py     핑키 Jupyter 터미널로 명령 실행 (bringup, 부저 스크립트)
  voice.py           노트북 스피커 안내 음성 (voice/person.mp3 · fire.mp3)
  robot_scripts/     핑키에서 실행하는 스크립트 (canon.py, siren.py)
  robot_files/       핑키에 복사해서 쓰는 설정 (slam_params.yaml: 작은 경기장용 SLAM 설정)
dashboard/
  app.py             Streamlit 대시보드
  teleop.html        수동 조작 패드 (방향키 · 버튼 → /cmd_vel)
detector/
  detector.py        화재 · 요구조자 · 핑키프로 감지 서버 (YOLO → 박스 그린 MJPEG + 감지 결과 JSON, :8001)
  models/            학습된 YOLO 모델 (emergency_v1.pt, fire_v1.pt, pinky_v1.pt)
  train_pinky.py     핑키프로 모델 학습 (datasets/pinky → models/pinky_v1.pt)
  datasets/pinky/    핑키프로 학습 데이터 (사진 40장 + YOLO 라벨 + data.yaml)
data/                (git 제외) robot_setup.json, screenshots/, maps/
Docs/                개발 일지
```

## 문제 해결

| 증상 | 원인 · 해결 |
|---|---|
| 📶 ✅ 인데 토픽이 ❌ | 핑키에서 bringup 이 꺼져 있음 → **▶ 시작**. 또는 도메인이 바뀌었는데 서버를 재시작 안 함 |
| PC 의 `ros2 topic list` 에 핑키 토픽이 안 보임 | 멀티캐스트 차단. `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` + 핑키 IP 를 `CYCLONEDDS_URI` 피어로 지정 |
| 두 로봇 배터리 값이 섞임 | 두 로봇이 같은 도메인이거나, 한 프로세스에서 도메인 구분 없이 피어를 줌 (서버는 도메인마다 따로 지정) |
| 블루투스 연결 실패 | Pinky Studio 가 켜져 있음 / 핑키가 멀리 있음 |
| 핑키가 갑자기 사라짐 (ping 실패) | 배터리 부족으로 꺼짐 → 충전 |
| 카메라 화면이 안 나옴 | 핑키 재부팅 후 카메라 스트리머가 꺼져 있음 → **📷 카메라 켜기**. 켠 뒤에도 안 보이면 브라우저 새로고침 (F5): 실패했던 영상 칸은 자동으로 다시 연결하지 않음 |
| 🧠 감지 토글을 켜면 "감지 서버에 연결할 수 없어요" | 감지 서버가 꺼져 있음 → `cd detector && .venv/bin/uvicorn detector:app --port 8001` |
| 감지 결과가 "⏳ 카메라 영상에 연결할 수 없어요" | 핑키 카메라가 꺼져 있음 (위 항목) |
| pip 설치 중 `No space left on device` | 디스크 부족. `pip cache purge` 로 캐시 정리, 설치는 `--no-cache-dir` |

## 🤖 핑키프로 인식

카메라 영상에서 다른 핑키프로 로봇을 찾아 분홍 박스(`pinky`)로 표시해요.

- 모델: `detector/models/pinky_v1.pt` (YOLOv8n). pinky2 카메라로 찍은 핑키프로 사진 40장(앞 · 옆 · 뒤, 30~100 cm)으로 학습 (학습 32장 / 검증 8장)
- 성능: 검증 사진 8장 모두 찾음 (신뢰도 0.87~0.97, mAP50 1.0 · mAP50-95 0.85). 사진이 모두 같은 교실 · 같은 바닥이라 다른 장소 · 조명 · 아주 먼 로봇은 놓칠 수 있음 → 그 장면 사진을 추가해서 다시 학습
- 감지 서버는 모델 파일이 있으면 자동으로 같이 돌림 (`GET /health` 의 `models` 에 `pinky_v1.pt` 가 보이면 켜진 것). `GET /robots/{id}/detections` 의 `pinkies` 로 보이는 핑키 박스만 따로 받을 수 있음
- 지금은 **표시만** 해요 (피하기 · 양보 같은 동작은 없음)

### 다시 학습하기

1. 핑키프로가 보이는 사진 추가: 대시보드 📸 스크린샷(`data/screenshots/`) 등, 여러 각도 · 거리 · 장소에서
2. 라벨링: YOLO 형식(`0 cx cy w h`, 0~1 비율), 클래스 이름 `pinky` (Roboflow · labelImg · CVAT 등)
3. 사진은 `detector/datasets/pinky/images/train`, 라벨(사진과 같은 이름의 `.txt`)은 `labels/train` 에 (5장 중 1장 정도는 `val`)
4. 학습 → 끝나면 `models/pinky_v1.pt` 로 복사됨, 감지 서버 다시 켜기

```bash
cd detector
.venv/bin/python train_pinky.py                 # 기본 120번, CPU (몇 분 ~ 수십 분)
.venv/bin/python train_pinky.py --epochs 150 --device 0   # GPU 가 있으면
```

- 검증 사진이 적어서 점수가 출렁이므로 일찍 끝내지 않고 끝까지 학습한 모델(`last.pt`)을 씀 (`--patience N` 으로 일찍 끝내기 가능)
- 학습 결과 그래프 · 중간 모델은 `detector/runs/pinky/` (git 제외)

## 개발 일지

- [1일차 (2026-11-19)](Docs/1일차.html) — FastAPI 서버, 화재 지점 API, ROS2 카메라 스트림, Streamlit 대시보드
- 2일차 (2026-11-21) — 실물 핑키 2대 연결: 연결 확인, 블루투스 설정, 도메인별 접속(CycloneDDS), 라이다 · odom · 배터리, bringup 버튼, 수동 조작, 부저 · 사이렌, 스크린샷, 요구조자 감지(YOLO `emergency_v1.pt` → 대시보드 카메라 박스), SLAM 지도 만들기
- 2026-11-26 — 🤖 핑키프로 인식: pinky2 카메라 사진 40장 라벨링 → YOLOv8n 학습(`pinky_v1.pt`) → 감지 서버에 세 번째 모델로 추가 (분홍 박스, `/detections` 의 `pinkies`), 학습 스크립트 `train_pinky.py`
