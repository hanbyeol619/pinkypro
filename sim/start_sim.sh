#!/usr/bin/env bash
# HotPinky-119 MuJoCo 시뮬레이션 켜기 — 로봇 2대를 실물과 같은 ROS 도메인으로
#
#   sim/start_sim.sh              # pinky1(도메인 3) + pinky2(도메인 0), MuJoCo 창 2개
#   sim/start_sim.sh --no-viewer  # 창 없이 (카메라 · 라이다는 그대로 나옴)
#   sim/start_sim.sh --cpu        # 그래픽 카드 없이 CPU 로 그리기 (느림)
#   끄기: Ctrl+C
#
# 세계가 2개(로봇마다 하나)라서 두 로봇은 서로 안 보인다. 경기장 · 촛불 위치는 같다.
# 관제 서버는 PINKY_SIM=1 로 켜야 로봇 IP 대신 이 PC(127.0.0.1)를 본다 → ./start_all.sh --sim 이 둘 다 해 줌.

cd "$(dirname "$(readlink -f "$0")")" || exit 1     # sim/ 폴더
SIM=$PWD
VIEWER=true; GPU=true
for a in "$@"; do
  case $a in
    --no-viewer) VIEWER=false ;;
    --cpu) GPU=false ;;
    -h|--help) sed -n 2,10p "$0"; exit 0 ;;
  esac
done

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
PINKY_WS=${PINKY_WS:-$HOME/pinky_pro}                  # 공식 핑키 패키지(pinky_mujoco) 를 빌드한 곳
# shellcheck disable=SC1091
source "$PINKY_WS/install/setup.bash" || { echo "[시뮬] $PINKY_WS/install 이 없어요 (pinky_pro 빌드 필요)"; exit 1; }
python3 -c "import mujoco, trimesh" 2>/dev/null || {
  echo "[시뮬] mujoco 가 없어요 → pip install --user --break-system-packages \"mujoco==3.6.0\" \"trimesh>=4,<5\" \"pycollada>=0.9,<1\""; exit 1; }

# 관제 서버와 같은 통신 방식(CycloneDDS) + 같은 PC 안에서만 찾기
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain id="any"><Discovery><Peers><Peer address="127.0.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'

OFFICIAL=$(ros2 pkg prefix pinky_mujoco)/share/pinky_mujoco/config/mujoco.yaml
python3 "$SIM/make_world.py" "$OFFICIAL" || exit 1   # 경기장 + 로봇별 시작 위치 파일
CACHE=$HOME/.cache/hotpinky_sim

PIDS=()
cleanup() { trap - INT TERM EXIT; echo "[시뮬] 끄는 중..."; for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 2; for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM EXIT
set -m                                                 # 로봇마다 따로 묶어서 끌 때 같이 끔

start_robot() {                                        # start_robot pinky1 3
  local rid=$1 domain=$2
  echo "[시뮬] $rid 켜는 중 (ROS_DOMAIN_ID=$domain)"
  ROS_DOMAIN_ID=$domain ros2 launch "$SIM/hotpinky_sim.launch.py" robot:="$rid" \
      world:="$CACHE/arena.world" physics_config:="$CACHE/$rid.yaml" viewer:=$VIEWER use_gpu:=$GPU \
      > >(while IFS= read -r l; do printf '[%s] %s\n' "$rid" "$l"; done) 2>&1 &
  PIDS+=($!)
}
start_robot pinky1 3
start_robot pinky2 0
echo "[시뮬] 켜짐. 끄기: Ctrl+C"
wait
