"""핑키에서 실행하는 스크립트: 출동 경광등 (LED 가 경찰차처럼 빨강/파랑으로 번쩍임, 소리 없음, 약 20초).

서버(app/robot_shell.py) 가 이 파일을 핑키에 복사해서 실행한다. pinkylib.LED(8개 RGB) 만 사용 (부저는 안 씀 → 도착해서 사이렌을 켤 때까지 조용히 달림).
"""  # 모듈 설명 (docstring)

import signal  # 종료 신호(SIGTERM) 받기
import sys  # sys.exit: 정상 종료 흐름으로 바꾸기
import time  # 시간 재기 · 기다리기

from pinkylib import LED  # 핑키 LED

DURATION = 20.0  # 전체 길이 [초] (도착해서 다른 표시가 시작되면 서버가 먼저 멈춤)
RED, BLUE, OFF = (255, 0, 0), (0, 0, 255), (0, 0, 0)  # LED 색 (R, G, B)
BLINK = 0.07  # 한 번 켜지거나 꺼지는 시간 [초]
PATTERN = ["R", "-", "R", "-", "R", "-", "B", "-", "B", "-", "B", "-"]  # 경찰차 경광등: 빨강 3번 번쩍 → 파랑 3번 번쩍 (R = 앞 절반 빨강, B = 뒤 절반 파랑, - = 모두 끔)

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # ■ 멈춤(pkill) 으로 멈춰도 아래 finally 가 실행되게

led = LED()  # LED 준비 (8개)
half = led.count // 2  # LED 절반 (앞 4개 / 뒤 4개)
start = time.monotonic()  # 시작 시각
try:  # 끝나거나 멈출 때 꼭 정리
    while (t := time.monotonic() - start) < DURATION:  # 20초 동안 (t = 지난 시간)
        step = PATTERN[int(t / BLINK) % len(PATTERN)]  # 지금 차례
        for i in range(led.count):  # LED 8개
            first = i < half  # 앞쪽 절반이면 True
            led.set_pixel(i, RED if step == "R" and first else BLUE if step == "B" and not first else OFF)  # 빨강은 앞 절반 · 파랑은 뒤 절반만 켬
        led.show()  # LED 에 적용
        time.sleep(0.02)  # 0.02초마다 갱신
finally:  # 끝나거나 멈출 때
    led.clear()  # LED 끄기
