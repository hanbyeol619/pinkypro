#!/bin/bash
# 모니터 화면 녹화 (X11 + GStreamer, 소리 없음) → ~/Videos/HotPinky/mission_<시각>.webm
#   tools/record_screen.sh start    # 녹화 시작 (백그라운드)
#   tools/record_screen.sh stop     # 녹화 끝 (파일 마무리)
#   tools/record_screen.sh status   # 녹화 중인지
# 초당 10장 · VP8: YOLO 감지가 CPU 를 쓰고 있어서 가볍게 잡음 (FPS=15 tools/record_screen.sh start 로 바꿀 수 있음)
OUT_DIR=~/Videos/HotPinky                      # 저장 폴더
PID_FILE=/tmp/hotpinky_record.pid              # 녹화 프로그램 번호
NAME_FILE=/tmp/hotpinky_record.name            # 지금 녹화 중인 파일 이름
case "$1" in
  start)
    if [ -f $PID_FILE ] && kill -0 "$(cat $PID_FILE)" 2>/dev/null; then echo "이미 녹화 중: $(cat $NAME_FILE)"; exit 0; fi
    mkdir -p $OUT_DIR
    f=$OUT_DIR/mission_$(date +%Y%m%d_%H%M%S).webm
    DISPLAY=${DISPLAY:-:1} setsid nohup gst-launch-1.0 -e -q ximagesrc use-damage=false show-pointer=true \
      ! video/x-raw,framerate=${FPS:-10}/1 ! videoconvert \
      ! vp8enc deadline=1 cpu-used=8 target-bitrate=4000000 threads=4 keyframe-max-dist=30 \
      ! webmmux ! filesink location="$f" > /tmp/hotpinky_record.log 2>&1 < /dev/null &
    echo $! > $PID_FILE; echo "$f" > $NAME_FILE
    sleep 1
    kill -0 "$(cat $PID_FILE)" 2>/dev/null && echo "녹화 시작: $f" || { echo "녹화를 못 켰어요:"; cat /tmp/hotpinky_record.log; exit 1; }
    ;;
  stop)
    if [ -f $PID_FILE ] && kill -0 "$(cat $PID_FILE)" 2>/dev/null; then
      kill -INT "$(cat $PID_FILE)"                # Ctrl+C 와 같은 신호 → -e 옵션이 파일을 제대로 마무리
      for i in $(seq 20); do kill -0 "$(cat $PID_FILE)" 2>/dev/null || break; sleep 0.5; done
      echo "녹화 끝: $(cat $NAME_FILE) ($(du -h "$(cat $NAME_FILE)" | cut -f1))"
    else echo "녹화 중이 아니에요"; fi
    rm -f $PID_FILE
    ;;
  status)
    if [ -f $PID_FILE ] && kill -0 "$(cat $PID_FILE)" 2>/dev/null; then echo "녹화 중: $(cat $NAME_FILE)"; else echo "녹화 중이 아니에요"; fi
    ;;
  *) echo "사용: $0 start | stop | status"; exit 1 ;;
esac
