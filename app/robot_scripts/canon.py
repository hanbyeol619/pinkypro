"""핑키에서 실행하는 스크립트: 부저로 파헬벨 캐논(Canon in D) 주요 선율 연주 (약 30초).

서버(app/robot_shell.py) 가 이 파일을 핑키에 복사해서 실행한다. 핑키의 pinkylib.Buzzer 사용 (GPIO 4번 PWM).
"""  # 모듈 설명 (docstring)

import signal  # 종료 신호(SIGTERM) 받기
import sys  # sys.exit: 정상 종료 흐름으로 바꾸기
import time  # 음 길이만큼 기다리기

import RPi.GPIO as GPIO  # 라즈베리파이 핀 제어 (정리할 때 사용)
from pinkylib import Buzzer  # 핑키 부저

NOTE = {  # 음 이름 → 주파수 [Hz]
    "B3": 246.94, "C#4": 277.18, "D4": 293.66, "E4": 329.63, "F#4": 369.99, "G4": 392.00,  # 낮은 음
    "A4": 440.00, "B4": 493.88, "C#5": 554.37, "D5": 587.33, "E5": 659.25, "F#5": 739.99,  # 가운데 음
    "G5": 783.99, "A5": 880.00,  # 높은 음
}  # NOTE 끝
BEAT = 0.45  # 4분음표 1박 길이 [초]

SONG = [  # (음, 박자) 목록. 박자 2 = 2분음표, 1 = 4분음표, 0.5 = 8분음표
    # 1) 느린 첫 선율
    ("F#5", 2), ("E5", 2), ("D5", 2), ("C#5", 2), ("B4", 2), ("A4", 2), ("B4", 2), ("C#5", 2),
    ("D5", 2), ("C#5", 2), ("B4", 2), ("A4", 2), ("G4", 2), ("F#4", 2), ("G4", 2), ("E4", 2),
    # 2) 4분음표 선율
    ("D4", 1), ("F#4", 1), ("A4", 1), ("G4", 1), ("F#4", 1), ("D4", 1), ("F#4", 1), ("E4", 1),
    ("D4", 1), ("B3", 1), ("D4", 1), ("A4", 1), ("G4", 1), ("B4", 1), ("A4", 1), ("G4", 1),
    # 3) 유명한 8분음표 빠른 선율
    ("F#5", 1), ("D5", 0.5), ("E5", 0.5), ("F#5", 1), ("D5", 0.5), ("E5", 0.5),
    ("F#5", 0.5), ("F#4", 0.5), ("G4", 0.5), ("A4", 0.5), ("B4", 0.5), ("C#5", 0.5), ("D5", 0.5), ("E5", 0.5),
    ("D5", 1), ("B4", 0.5), ("C#5", 0.5), ("D5", 1), ("D4", 0.5), ("E4", 0.5),
    ("F#4", 0.5), ("G4", 0.5), ("F#4", 0.5), ("E4", 0.5), ("F#4", 0.5), ("D4", 0.5), ("E4", 0.5), ("F#4", 0.5),
    ("D5", 4),  # 마무리
]  # SONG 끝

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # pkill(SIGTERM) 로 멈춰도 아래 finally 가 실행되게 (기본은 바로 죽어서 소리가 계속 남을 수 있음)

buzzer = Buzzer()  # 부저 준비 (GPIO 4번)
buzzer.buzzer_start(440)  # PWM 시작 (소리는 duty 0 이라 아직 안 남)
try:  # 중간에 멈춰도(pkill) 꼭 소리 끄기
    for name, beats in SONG:  # 음 하나씩
        buzzer.set_buzzer_freq(NOTE[name])  # 음 높이
        buzzer.set_buzzer_duty(50)  # 소리 켜기 (duty 50% = 가장 큰 소리)
        time.sleep(beats * BEAT * 0.9)  # 음 길이의 90% 동안 울림
        buzzer.set_buzzer_duty(0)  # 소리 끄기
        time.sleep(beats * BEAT * 0.1)  # 나머지 10% 쉼 → 같은 음이 이어져도 끊어져 들림
finally:  # 끝나거나 멈출 때
    buzzer.set_buzzer_duty(0)  # 소리 끄기
    buzzer.buzzer_stop()  # PWM 정지
    GPIO.cleanup([4])  # 부저 핀 정리 (다음 연주 때 "GPIO 사용중" 에러 안 나게)
