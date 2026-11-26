#!/usr/bin/env python3
# live_view.py : sensor_test 스케치 출력을 센서 이름별로 실시간 표시하는 터미널 뷰어
# 실행: python3 live_view.py   (종료: Ctrl+C)

import re      # "라벨:값" 문자열에서 숫자를 뽑기 위한 정규식 모듈
import sys     # 명령줄 인자(포트 경로) 읽기용
import time    # 아두이노 리셋 대기용

import serial  # pyserial: 시리얼 포트 통신 라이브러리

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/arduino"  # 포트 경로 (기본값: udev 고정 경로)
BAUD = 115200                                                 # 스케치의 Serial.begin 값과 동일
BAR_WIDTH = 30                                                # 막대 그래프 최대 길이(글자 수)


def bar(value, maximum=1023):                       # 0~1023 값을 막대(█) 문자열로 변환
    n = int(value / maximum * BAR_WIDTH)            # 값 비율만큼 칸 수 계산
    return "█" * n + "·" * (BAR_WIDTH - n)          # 채운 칸 + 빈 칸


def main():
    ser = serial.Serial(PORT, BAUD, timeout=1)      # 포트 열기 (열면 아두이노가 리셋됨)
    time.sleep(2)                                   # 리셋 후 부팅 대기
    ser.reset_input_buffer()                        # 리셋 중 쌓인 찌꺼기 데이터 버리기
    print("\033[2J", end="")                        # 터미널 화면 전체 지우기
    while True:                                     # Ctrl+C 누를 때까지 반복
        line = ser.readline().decode(errors="replace")  # 한 줄 읽어서 문자열로 변환
        d = {k: int(v) for k, v in re.findall(r"(\w+):(\d+)", line)}  # {"A0":469, "D2":1, ...}
        if "A0" not in d:                           # 시작 메시지 등 데이터가 아닌 줄은 건너뜀
            continue
        flame = d["D2"] == 0                        # 불꽃 센서는 감지 시 LOW(0)
        print("\033[H", end="")                     # 커서를 맨 위로 (화면을 덮어써서 갱신)
        print(f"  HotPinky 센서 실시간 모니터  ({PORT}, {BAUD}bps)  종료: Ctrl+C\n")
        status = "\033[41;97m  🔥 불꽃 감지!  \033[0m" if flame else "\033[42;30m  정상 (감지 없음)  \033[0m"
        print(f"  불꽃 센서 (D2) : {d['D2']}  {status}      \n")  # 감지 시 빨간 배경
        for pin in ("A0", "A1"):                    # 열감지 센서 두 개
            v = d[pin]                              # 원시 값 0~1023
            volt = v * 5 / 1023                     # 전압으로 환산 (5V 기준)
            print(f"  열감지 ({pin})  : {v:4d}  {volt:4.2f}V  {bar(v)}")
        print("\n  " + time.strftime("%H:%M:%S"))   # 마지막 갱신 시각


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:                       # Ctrl+C 로 종료할 때 에러 메시지 대신 깔끔하게
        print("\n종료")
