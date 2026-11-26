#!/usr/bin/env bash
# HotPinky-119 한 번에 켜기 — 터미널 하나로 서버 · 대시보드 · 감지 서버 + 로봇 준비까지
#
#   ./start_all.sh                                  # 저장된 IP(data/robot_setup.json) 로 실행
#   ./start_all.sh 192.168.204.61 192.168.204.63    # pinky1 IP, pinky2 IP 직접 지정
#   ./start_all.sh - 192.168.204.63                 # pinky1 은 저장값, pinky2 만 지정 ( - = 건너뛰기)
#   ./start_all.sh --no-yolo                        # 감지 서버(:8001) 없이
#   ./start_all.sh --no-bringup                     # 로봇 bringup 을 자동으로 켜지 않음 (확인만)
#   ./start_all.sh --sim                            # 실물 대신 MuJoCo 시뮬레이션 로봇 2대 (sim/start_sim.sh)
#   ./start_all.sh --sim --no-viewer                # 시뮬레이션 창 없이
#   끄기: Ctrl+C  (세 개 모두 같이 꺼져요. 로봇 bringup 은 계속 켜져 있어요)
#
# 로그는 한 화면에 섞여서 나오고, 줄 앞의 [서버] [대시] [감지] [로봇] 으로 구분해요.

cd "$(dirname "$(readlink -f "$0")")" || exit 1     # 이 파일이 있는 곳 = 저장소 맨 위
ROOT=$PWD
API=http://127.0.0.1:8000
G=$'\033[32m'; R=$'\033[31m'; Y=$'\033[33m'; C=$'\033[36m'; M=$'\033[35m'; B=$'\033[1m'; N=$'\033[0m'

# ---------- 옵션 ----------
YOLO=1
BRINGUP=1
SIMMODE=0
SIM_ARGS=()
IPS=()
for a in "$@"; do
  case $a in
    --no-yolo) YOLO=0 ;;
    --no-bringup) BRINGUP=0 ;;
    --sim) SIMMODE=1 ;;
    --no-viewer|--cpu) SIM_ARGS+=("$a") ;;
    -h|--help) sed -n 2,13p "$0"; exit 0 ;;
    *) IPS+=("$a") ;;
  esac
done
[ -n "${IPS[0]}" ] && [ "${IPS[0]}" != - ] && export PINKY1_IP=${IPS[0]}
[ -n "${IPS[1]}" ] && [ "${IPS[1]}" != - ] && export PINKY2_IP=${IPS[1]}
export PYTHONUNBUFFERED=1                          # 로그가 바로바로 찍히게
[ $SIMMODE = 1 ] && export PINKY_SIM=1             # 관제 서버가 실물 IP 대신 이 PC 의 시뮬레이션 로봇을 봄
[ $SIMMODE = 1 ] && export CAMERA_HFOV=${CAMERA_HFOV:-66}   # 시뮬 카메라 가로 시야각 66° (공식 pinky_mujoco 1.1519 rad, 실물은 62°)

say()  { echo "${B}[시작]${N} $*"; }
rlog() { echo "${G}${B}[로봇]${N} $*"; }
fail() { echo "${R}${B}[오류]${N} $*"; exit 1; }

# ---------- 준비물 확인 ----------
[ -f /opt/ros/jazzy/setup.bash ] || fail "ROS2 Jazzy 가 없어요 (/opt/ros/jazzy)"
[ -x .venv/bin/uvicorn ]          || fail "서버 venv 가 없어요 → README 의 '설치' 에서 .venv 만들기"
[ -x dashboard/.venv/bin/streamlit ] || fail "대시보드 venv 가 없어요 → cd dashboard && python3 -m venv .venv && .venv/bin/pip install streamlit requests"
command -v curl >/dev/null        || fail "curl 이 없어요 → sudo apt install -y curl"
if [ $YOLO = 1 ]; then
  if [ ! -x detector/.venv/bin/uvicorn ]; then
    echo "${Y}[감지] detector/.venv 가 없어서 감지 서버는 건너뛰어요 (나머지는 정상 실행)${N}"; YOLO=0
  elif [ ! -f "${YOLO_MODEL:-detector/models/emergency_v1.pt}" ]; then
    echo "${Y}[감지] 모델 파일(detector/models/emergency_v1.pt)이 없어서 감지 서버는 건너뛰어요${N}"; YOLO=0
  fi
fi

# ---------- 예전에 켜 둔 것 정리 (Address already in use 방지) ----------
pkill -f "uvicorn app.main:app" 2>/dev/null
pkill -f "streamlit run app.py" 2>/dev/null
pkill -f "uvicorn detector:app" 2>/dev/null
pkill -f "ekf_node .*__node:=hotpinky_ekf_d" 2>/dev/null   # 예전 방식(PC 에서 돌리던 EKF) 이 남아 있으면 끔 (지금은 핑키 안에서 실행: app/robot_shell.py ekf_start)
[ $SIMMODE = 1 ] && { pkill -f "hotpinky_sim.launch.py"; pkill -f "sim/bridge.py"; } 2>/dev/null
sleep 1

# ---------- 실행 도우미 ----------
set -m                                             # 프로그램마다 따로 묶어서, 끌 때 자식까지 같이 끔
PIDS=(); NAMES=()
prefix() { while IFS= read -r line; do printf '%s %s\n' "$1" "$line"; done; }
run() {                                            # run "<이름>" "<꼬리표>" <폴더> <명령...>
  local name=$1 tag=$2 dir=$3; shift 3
  ( cd "$dir" && exec "$@" ) > >(prefix "$tag") 2>&1 &
  PIDS+=($!); NAMES+=("$name"); disown
}

cleanup() {
  trap - INT TERM EXIT
  echo; say "모두 끄는 중..."
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  say "${G}모두 꺼졌어요. 수고했어요 🙂${N}  (로봇 bringup 은 켜져 있어요. 끄려면 대시보드의 bringup 끄기)"
  exit 0
}
trap cleanup INT TERM EXIT

# JSON 한 칸 꺼내기:  echo '{"a":{"b":1}}' | jget a.b   → 1   (없으면 빈칸)
jget() {
  python3 -c '
import json, sys
try:
    v = json.load(sys.stdin)
    for k in sys.argv[1].split("."):
        v = v[k]
except Exception:
    v = None
print("" if v is None else (str(v).lower() if isinstance(v, bool) else v))' "$1"
}

# ---------- 0) 시뮬레이션 (--sim) ----------
if [ $SIMMODE = 1 ]; then
  say "시뮬레이션 켜는 중 (MuJoCo 로봇 2대: pinky1=도메인 3, pinky2=도메인 0)"
  run "시뮬레이션" "${G}[시뮬]${N}" "$ROOT" sim/start_sim.sh "${SIM_ARGS[@]}"
fi

# ---------- 1) 관제 서버 :8000 ----------
say "관제 서버 켜는 중 (:8000)  pinky1=${PINKY1_IP:-저장값}  pinky2=${PINKY2_IP:-저장값}"
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
run "서버" "${C}[서버]${N}" "$ROOT" .venv/bin/uvicorn app.main:app --reload --reload-dir app --timeout-graceful-shutdown 2

for i in $(seq 1 30); do                           # 서버가 뜰 때까지 최대 30초 기다림
  curl -s -o /dev/null "$API/health" && break
  sleep 1
done
curl -s -o /dev/null "$API/health" || fail "관제 서버가 30초 안에 안 켜졌어요. 위의 [서버] 로그를 확인하세요"
say "${G}관제 서버 OK${N}"

# ---------- 2) 감지 서버 :8001 ----------
if [ $YOLO = 1 ]; then
  say "감지 서버 켜는 중 (:8001, 모델 올리는 데 10초쯤 걸려요)"
  run "감지 서버" "${M}[감지]${N}" "$ROOT/detector" .venv/bin/uvicorn detector:app --port 8001
fi

# ---------- 3) 대시보드 :8501 ----------
say "대시보드 켜는 중 (:8501)"
# headless: 첫 실행 때 이메일 묻는 질문 없이 바로 켜짐
run "대시보드" "${Y}[대시]${N}" "$ROOT/dashboard" .venv/bin/streamlit run app.py \
    --server.headless true --browser.gatherUsageStats false

for i in $(seq 1 20); do
  curl -s -o /dev/null http://127.0.0.1:8501 && break
  sleep 1
done
say "${G}대시보드 OK${N} → ${B}http://localhost:8501${N}"
command -v xdg-open >/dev/null && (xdg-open http://localhost:8501 >/dev/null 2>&1 &)

# ---------- 4) 로봇 준비: ping → bringup → 라이다 확인 ----------
ROBOT_STATE=()                                     # 로봇마다 마지막 상태 (나중에 바뀌면 알려 주기)
check_robot() {                                    # check_robot pinky1
  local rid=$1 link ip net br scan odom
  link=$(curl -s -m 10 "$API/robots/$rid/link")
  ip=$(echo "$link" | jget ip)
  net=$(echo "$link" | jget network)
  if [ -z "$ip" ]; then
    rlog "${Y}$rid: IP 를 몰라요${N} → 대시보드 블루투스 카드에서 '상태 읽기' 를 하거나, ./start_all.sh <pinky1 IP> <pinky2 IP> 로 다시 실행"
    ROBOT_STATE[$2]="noip"; return
  fi
  if [ "$net" != true ]; then
    rlog "${R}$rid ($ip): 응답 없음${N}"
    rlog "   ① 로봇 전원 · 와이파이 확인 (노트북과 같은 와이파이인지: 지금 노트북은 '$(iwgetid -r 2>/dev/null || echo ?)')"
    rlog "   ② IP 가 바뀌었을 수 있어요 → 대시보드 블루투스 카드에서 새 IP 확인 후 Ctrl+C, ./start_all.sh <새 IP> 로 다시 실행"
    ROBOT_STATE[$2]="down"; return
  fi
  rlog "$rid ($ip): ${G}응답 OK${N}"

  if [ $SIMMODE = 1 ]; then br=true                # 시뮬레이션은 bringup 이 없음 (시뮬레이터가 바로 데이터를 냄)
  else br=$(curl -s -m 20 "$API/robots/$rid/bringup" | jget running)
  if [ "$br" = true ]; then
    rlog "$rid: bringup ${G}이미 켜져 있음${N}"
  elif [ "$br" = false ] && [ $BRINGUP = 1 ]; then
    rlog "$rid: bringup 꺼져 있음 → ${B}자동으로 켜요${N} (바퀴 모터가 켜져요. 로봇을 바닥 안전한 곳에!)"
    br=$(curl -s -m 60 -X POST "$API/robots/$rid/bringup/start" | jget running)
    if [ "$br" = true ]; then rlog "$rid: bringup ${G}켜짐${N}"
    else rlog "${R}$rid: bringup 을 못 켰어요${N} → 로봇 Jupyter(http://$ip:8888) 터미널에서 ~/hotpinky_bringup.log 확인"; fi
  elif [ "$br" = false ]; then
    rlog "${Y}$rid: bringup 꺼져 있음${N} (--no-bringup 이라 그대로 둠. 대시보드에서 켜세요)"
  else
    rlog "${Y}$rid: bringup 상태를 못 읽었어요${N} → 로봇 Jupyter(:8888) 가 열려 있는지 확인"
  fi
  fi

  if [ "$br" = true ]; then                        # 라이다 · 바퀴 데이터가 노트북까지 오는지 (처음엔 10초쯤 걸림)
    rlog "$rid: 라이다(/scan) · 바퀴(/odom) 데이터 기다리는 중 (최대 25초)..."
    for i in $(seq 1 25); do
      link=$(curl -s -m 10 "$API/robots/$rid/link")
      scan=$(echo "$link" | jget topics./scan); odom=$(echo "$link" | jget topics./odom)
      [ "${scan:-0}" -gt 0 ] 2>/dev/null && [ "${odom:-0}" -gt 0 ] 2>/dev/null && break
      sleep 1
    done
    if [ "${scan:-0}" -gt 0 ] 2>/dev/null && [ "${odom:-0}" -gt 0 ] 2>/dev/null; then
      rlog "${G}${B}🟢 $rid 준비 완료${N} (라이다 · 바퀴 데이터가 들어와요)"
      ROBOT_STATE[$2]="ok"; return
    fi
    rlog "${Y}🟡 $rid: 로봇은 켜졌는데 데이터가 노트북까지 안 와요${N} (/scan=${scan:-?}, /odom=${odom:-?})"
    rlog "   → ROS 통신 문제예요: 도메인 번호(pinky1=3, pinky2=0)와 로봇 ~/.bashrc 의 ROS_STATIC_PEERS / RMW 설정 확인"
  fi
  ROBOT_STATE[$2]="half"
}

echo
say "로봇 확인 중... (bringup 확인은 로봇당 몇 초 걸려요)"
check_robot pinky1 0
check_robot pinky2 1

echo
echo "${G}${B}✅ 준비 완료${N}"
echo "   대시보드  → ${B}http://localhost:8501${N}"
echo "   API 문서  → $API/docs"
[ $YOLO = 1 ] && echo "   감지 서버 → http://127.0.0.1:8001"
for i in 0 1; do
  rid=pinky$((i + 1))
  case ${ROBOT_STATE[$i]} in
    ok) echo "   $rid    → ${G}🟢 준비 완료${N}" ;;
    half) echo "   $rid    → ${Y}🟡 켜졌지만 데이터 없음${N}" ;;
    *) echo "   $rid    → ${R}🔴 연결 안 됨${N}" ;;
  esac
done
echo "   끄기: ${B}Ctrl+C${N}"
echo

# ---------- 계속 지켜보기: 프로그램이 죽거나 로봇 연결이 바뀌면 알려 주기 ----------
n=0
while true; do
  for idx in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$idx]}" 2>/dev/null; then
      echo "${R}${B}[경고] ${NAMES[$idx]} 이(가) 꺼졌어요. 위 로그를 보고 Ctrl+C 후 다시 실행하세요${N}"
      unset 'PIDS[$idx]'
    fi
  done
  n=$((n + 1))
  if [ $((n % 5)) = 0 ]; then                      # 10초마다 로봇 연결 확인
    for i in 0 1; do
      rid=pinky$((i + 1))
      net=$(curl -s -m 8 "$API/robots/$rid/link" | jget network)
      if [ "$net" = true ] && [[ ${ROBOT_STATE[$i]} == down ]]; then
        rlog "${G}$rid 다시 응답해요!${N}"; ROBOT_STATE[$i]="half"
      elif [ "$net" = false ] && [[ ${ROBOT_STATE[$i]} == ok || ${ROBOT_STATE[$i]} == half ]]; then
        rlog "${R}$rid 연결이 끊겼어요 (ping 응답 없음)${N}"; ROBOT_STATE[$i]="down"
      fi
    done
  fi
  sleep 2
done
