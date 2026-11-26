"""핑키에서 실행하는 스크립트: 소방차 사이렌 (부저 음이 오르내림 + LED 빨강/파랑 번갈아 깜빡임, 약 10초).

서버(app/robot_shell.py) 가 이 파일을 핑키에 복사해서 실행한다. pinkylib.Buzzer(GPIO 4) + pinkylib.LED(8개 RGB) 사용.
"""  # 모듈 설명 (docstring)

import math  # sin: 음 높이를 부드럽게 오르내리기
import signal  # 종료 신호(SIGTERM) 받기
import sys  # sys.exit: 정상 종료 흐름으로 바꾸기
import time  # 시간 재기 · 기다리기

import RPi.GPIO as GPIO  # 라즈베리파이 핀 제어 (정리할 때 사용)
from pinkylib import LED, Buzzer  # 핑키 LED, 부저

DURATION = 10.0  # 사이렌 길이 [초]
LOW, HIGH = 650, 1300  # 음 높이 범위 [Hz] (낮은 음 ↔ 높은 음)
PERIOD = 2.0  # 낮은 음 → 높은 음 → 낮은 음 한 바퀴 [초]
FLASH = 0.25  # LED 빨강/파랑 바꾸는 간격 [초]
RED, BLUE = (255, 0, 0), (0, 0, 255)  # LED 색 (R, G, B)

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # ■ 멈춤(pkill) 으로 멈춰도 아래 finally 가 실행되게

buzzer = Buzzer()  # 부저 준비
led = LED()  # LED 준비 (8개)
buzzer.buzzer_start(LOW)  # PWM 시작
buzzer.set_buzzer_duty(50)  # 소리 켜기 (계속 울리면서 높이만 바꿈)
half = led.count // 2  # LED 절반 (앞 4개 / 뒤 4개)
start = time.monotonic()  # 시작 시각
try:  # 끝나거나 멈출 때 꼭 정리
    while (t := time.monotonic() - start) < DURATION:  # 10초 동안 (t = 지난 시간)
        wave = (1 - math.cos(2 * math.pi * t / PERIOD)) / 2  # 0 → 1 → 0 으로 부드럽게 오르내리는 값 (2초 주기)
        buzzer.set_buzzer_freq(LOW + (HIGH - LOW) * wave)  # 음 높이: 650 → 1300 → 650 Hz (위잉~ 위잉~)
        flip = int(t / FLASH) % 2  # 0.25초마다 0 ↔ 1
        for i in range(led.count):  # LED 8개
            first = i < half  # 앞쪽 절반이면 True
            led.set_pixel(i, RED if first != bool(flip) else BLUE)  # 앞 절반 빨강 · 뒤 절반 파랑 → 0.25초마다 서로 바뀜
        led.show()  # LED 에 적용
        time.sleep(0.02)  # 0.02초마다 갱신 (초당 50번 → 음이 매끄럽게 변함)
finally:  # 끝나거나 멈출 때
    buzzer.set_buzzer_duty(0)  # 소리 끄기
    buzzer.buzzer_stop()  # PWM 정지
    GPIO.cleanup([4])  # 부저 핀 정리 (다음 연주 때 "GPIO 사용중" 에러 안 나게)
    led.clear()  # LED 끄기
