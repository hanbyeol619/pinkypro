"""핑키에서 실행하는 스크립트: 요구조자 조치 표시 (LED 초록 불이 한 칸씩 돌고 + "딩-동" 알림음, 약 6초).

서버(app/robot_shell.py) 가 이 파일을 핑키에 복사해서 실행한다. siren.py 와 같은 pinkylib.Buzzer(GPIO 4) + pinkylib.LED(8개 RGB) 사용.
"""  # 모듈 설명 (docstring)

import signal  # 종료 신호(SIGTERM) 받기
import sys  # sys.exit: 정상 종료 흐름으로 바꾸기
import time  # 시간 재기 · 기다리기

import RPi.GPIO as GPIO  # 라즈베리파이 핀 제어 (정리할 때 사용)
from pinkylib import LED, Buzzer  # 핑키 LED, 부저

DURATION = 6.0  # 전체 길이 [초]
DING, DONG = 988, 784  # 알림음 두 음 [Hz] (시 → 솔)
BEAT = 1.5  # "딩-동" 한 번의 길이 [초] (딩 0.3초 · 동 0.5초 · 쉼)
STEP = 0.1  # LED 불이 한 칸 옮겨 가는 간격 [초]
GREEN, DIM = (0, 255, 60), (0, 30, 8)  # 밝은 초록 (지금 칸) · 어두운 초록 (나머지)

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # ■ 멈춤(pkill) 으로 멈춰도 아래 finally 가 실행되게

buzzer = Buzzer()  # 부저 준비
led = LED()  # LED 준비 (8개)
buzzer.buzzer_start(DING)  # PWM 시작
buzzer.set_buzzer_duty(0)  # 처음엔 소리 끔
start = time.monotonic()  # 시작 시각
try:  # 끝나거나 멈출 때 꼭 정리
    while (t := time.monotonic() - start) < DURATION:  # 6초 동안 (t = 지난 시간)
        beat = t % BEAT  # 이번 "딩-동" 안에서 지난 시간
        if beat < 0.3:  # 딩
            buzzer.set_buzzer_freq(DING)  # 높은 음
            buzzer.set_buzzer_duty(50)  # 소리 켜기
        elif beat < 0.8:  # 동
            buzzer.set_buzzer_freq(DONG)  # 낮은 음
            buzzer.set_buzzer_duty(50)  # 소리 켜기
        else:  # 쉼
            buzzer.set_buzzer_duty(0)  # 소리 끄기
        on = int(t / STEP) % led.count  # 지금 밝게 켤 칸 (0.1초마다 다음 칸)
        for i in range(led.count):  # LED 8개
            led.set_pixel(i, GREEN if i == on else DIM)  # 한 칸만 밝게 → 빙글빙글 도는 것처럼 보임
        led.show()  # LED 에 적용
        time.sleep(0.02)  # 0.02초마다 갱신
finally:  # 끝나거나 멈출 때
    buzzer.set_buzzer_duty(0)  # 소리 끄기
    buzzer.buzzer_stop()  # PWM 정지
    GPIO.cleanup([4])  # 부저 핀 정리 (다음 연주 때 "GPIO 사용중" 에러 안 나게)
    led.clear()  # LED 끄기
