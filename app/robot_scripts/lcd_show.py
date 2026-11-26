"""핑키에서 실행하는 스크립트: LCD(320×240) 에 지금 상황에 맞는 화면을 계속 그림.

서버(app/robot_shell.py 의 lcd_set) 가 이 파일을 핑키에 복사해서 켜 두고, 상황이 바뀔 때마다 /tmp/hotpinky_lcd_state 에 한 줄을 씀.
  "search"            → 그 화면을 계속
  "fire 4 search"     → fire 를 4초 보여 주고 search 로 돌아감
화면: idle(기본 표정) · happy(웃는 표정) · search(탐색 중) · fire(화재 발견) · person(요구조자 발견)
      dispatch(출동) · extinguish(화재 진압 중) · rescue(구조 중) · home(복귀 중)
표정은 제조사 GIF (pinky_emotion/emotion/*.gif), 나머지는 PIL 로 직접 그림. LCD 드라이버는 제조사 pinky_lcd 그대로 사용.
"""  # 모듈 설명 (docstring)

import math  # sin · cos: 움직이는 그림
import os  # 파일이 바뀐 시각 확인
import signal  # 종료 신호(SIGTERM) 받기
import sys  # sys.exit
import threading  # GIF 는 읽는 데 몇 초 걸려서 뒤에서 읽음
import time  # 시간 재기 · 기다리기

from PIL import Image, ImageDraw, ImageFont, ImageSequence  # 그림 그리기 · GIF 읽기

try:  # LCD 드라이버 (제조사)
    from pinky_emotion.pinky_lcd import LCD  # ROS 패키지 안의 것 (터미널에 ROS 환경이 잡혀 있으면)
except ImportError:  # 없으면
    from pinky_lcd.pinky_lcd import LCD  # pip 로 깔린 것

STATE_FILE = "/tmp/hotpinky_lcd_state"  # 서버가 쓰는 상황 파일
GIF_DIR = "/home/pinky/pinky_pro/install/pinky_emotion/share/pinky_emotion/emotion"  # 제조사 표정 GIF 폴더
FONT_FILE = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"  # 한글이 들어 있는 글꼴
W, H = 320, 240  # 화면 크기 (가로로 긴 방향, LCD 드라이버가 돌려서 보냄)
FPS = 4.0  # 초당 그리는 횟수 (핑키 CPU 를 Nav2 · 라이다가 쓰고 있어서 낮게)
GIFS = {"idle": "basic", "happy": "happy"}  # 상황 → 표정 GIF 이름
GIF_SKIP = 4  # GIF 는 4장 중 1장만 읽음 (메모리 · 읽는 시간 절약)

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # pkill 로 멈춰도 아래 finally 가 실행되게


def font(size: int):  # 글꼴 (없으면 기본 글꼴: 한글은 네모로 나옴)
    try:  # 글꼴 파일이 없을 수 있으니
        return ImageFont.truetype(FONT_FILE, size)  # 한글 글꼴
    except OSError:  # 없음
        return ImageFont.load_default()  # 기본


BIG, MID = font(46), font(30)  # 큰 글자 · 중간 글자


def text_center(d: ImageDraw.ImageDraw, y: int, text: str, f, fill):  # 가로 가운데에 글자 쓰기
    w = d.textlength(text, font=f)  # 글자 폭
    d.text(((W - w) / 2, y), text, font=f, fill=fill)  # 쓰기


def draw_search(d, t):  # 탐색 중: 레이더가 빙글빙글
    d.rectangle([0, 0, W, H], fill=(8, 24, 48))  # 어두운 파랑 바탕
    cx, cy, r = W // 2, 100, 82  # 레이더 가운데 · 반지름
    for k in (1.0, 0.66, 0.33):  # 동심원 3개
        d.ellipse([cx - r * k, cy - r * k, cx + r * k, cy + r * k], outline=(40, 160, 120), width=2)  # 원
    a = t * 2.5  # 바늘 각도 (2.5 rad/s)
    for i in range(6):  # 바늘 + 뒤따르는 흐린 자국
        b = a - i * 0.12  # 조금씩 뒤
        d.line([cx, cy, cx + r * math.cos(b), cy + r * math.sin(b)], fill=(60, 255 - i * 35, 160 - i * 20), width=3)  # 선
    text_center(d, 188, "탐색 중", MID, (200, 255, 230))  # 글자


def draw_fire(d, t):  # 화재 발견: 빨강/주황 깜빡임 + 불꽃
    on = int(t * 4) % 2  # 초당 4번 바뀜
    d.rectangle([0, 0, W, H], fill=(200, 30, 0) if on else (255, 120, 0))  # 바탕
    cx, base, s = W // 2, 150, 1.0 + 0.12 * math.sin(t * 12)  # 불꽃 위치 · 일렁임
    d.polygon([(cx - 55 * s, base), (cx - 30, base - 70 * s), (cx - 12, base - 40), (cx, base - 125 * s), (cx + 14, base - 45), (cx + 32, base - 80 * s), (cx + 55 * s, base)], fill=(255, 220, 40))  # 바깥 불꽃 (노랑)
    d.polygon([(cx - 28, base), (cx - 8, base - 45 * s), (cx, base - 75 * s), (cx + 10, base - 40 * s), (cx + 28, base)], fill=(255, 255, 255))  # 안쪽 불꽃 (흰색)
    text_center(d, 168, "화재 발견!", BIG, (255, 255, 255))  # 글자


def draw_person(d, t):  # 요구조자 발견: 노랑/검정 깜빡임 + SOS
    on = int(t * 3) % 2  # 초당 3번 바뀜
    bg, fg = ((255, 210, 0), (20, 20, 20)) if on else ((20, 20, 20), (255, 210, 0))  # 바탕 · 글자 색을 서로 바꿈
    d.rectangle([0, 0, W, H], fill=bg)  # 바탕
    text_center(d, 30, "SOS", font(90), fg)  # 큰 글자
    text_center(d, 168, "요구조자 발견!", MID, fg)  # 글자


def draw_dispatch(d, t):  # 출동: 빨강 바탕에 화살표가 오른쪽으로 흐름
    d.rectangle([0, 0, W, H], fill=(190, 20, 30))  # 빨강 바탕
    off = int(t * 120) % 60  # 화살표가 흐르는 양 [px]
    for x in range(-60 + off, W + 60, 60):  # 화살표 여러 개
        d.polygon([(x, 50), (x + 30, 50), (x + 55, 95), (x + 30, 140), (x, 140), (x + 25, 95)], fill=(255, 255, 255))  # ≫ 모양
    text_center(d, 160, "출동!", BIG, (255, 255, 255))  # 글자


def draw_extinguish(d, t):  # 화재 진압 중: 파랑 바탕에 물방울이 떨어짐
    d.rectangle([0, 0, W, H], fill=(10, 70, 170))  # 파랑 바탕
    for i in range(9):  # 물방울 9개
        x = 20 + i * 35  # 가로 위치
        y = (t * 160 + i * 47) % 170 - 20  # 세로 위치 (아래로 떨어지고 다시 위에서)
        d.ellipse([x - 9, y, x + 9, y + 22], fill=(170, 225, 255))  # 방울
        d.polygon([(x - 8, y + 6), (x, y - 14), (x + 8, y + 6)], fill=(170, 225, 255))  # 방울 꼭지
    d.rectangle([0, 158, W, H], fill=(10, 70, 170))  # 글자 자리는 비움
    text_center(d, 168, "화재 진압 중", MID, (255, 255, 255))  # 글자


def draw_rescue(d, t):  # 구조 중: 초록 바탕에 흰 십자가가 커졌다 작아짐
    d.rectangle([0, 0, W, H], fill=(0, 140, 70))  # 초록 바탕
    cx, cy, s = W // 2, 88, 46 + 8 * math.sin(t * 5)  # 십자가 가운데 · 크기
    d.rectangle([cx - s, cy - s / 3, cx + s, cy + s / 3], fill=(255, 255, 255))  # 가로 막대
    d.rectangle([cx - s / 3, cy - s, cx + s / 3, cy + s], fill=(255, 255, 255))  # 세로 막대
    text_center(d, 168, "구조 중", BIG, (255, 255, 255))  # 글자


def draw_home(d, t):  # 복귀 중: 집 모양 + 점이 하나씩 늘어남
    d.rectangle([0, 0, W, H], fill=(40, 50, 70))  # 회색빛 파랑 바탕
    cx = W // 2  # 가운데
    d.polygon([(cx - 70, 95), (cx, 30), (cx + 70, 95)], fill=(120, 220, 140))  # 지붕
    d.rectangle([cx - 50, 95, cx + 50, 150], fill=(230, 240, 235))  # 벽
    d.rectangle([cx - 14, 112, cx + 14, 150], fill=(40, 50, 70))  # 문
    text_center(d, 172, "복귀 중" + "." * (int(t * 2) % 4), MID, (230, 240, 235))  # 글자 (점 0~3개)


def draw_face(d, t):  # 표정 GIF 를 읽는 동안 · 없을 때: 눈 두 개 (가끔 깜빡임)
    d.rectangle([0, 0, W, H], fill=(0, 0, 0))  # 검정 바탕
    blink = (t % 4.0) > 3.8  # 4초마다 0.2초 동안 감음
    for cx in (100, 220):  # 왼눈 · 오른눈
        d.rounded_rectangle([cx - 34, 116, cx + 34, 124] if blink else [cx - 34, 70, cx + 34, 170], radius=20, fill=(255, 105, 180))  # 눈 (핑크)


DRAW = {"search": draw_search, "fire": draw_fire, "person": draw_person, "dispatch": draw_dispatch,  # 상황 → 그리는 함수
        "extinguish": draw_extinguish, "rescue": draw_rescue, "home": draw_home}  # (idle · happy 는 GIF)
gif_cache: dict = {}  # GIF 이름 → 장면들 (읽는 중이면 None)


def load_gif(name: str):  # GIF 를 뒤에서 읽어 gif_cache 에 넣음 (몇 초 걸림)
    try:  # 파일이 없을 수 있으니
        img = Image.open(os.path.join(GIF_DIR, f"{name}.gif"))  # 열기
        gif_cache[name] = [f.copy().convert("RGB").resize((W, H)) for i, f in enumerate(ImageSequence.Iterator(img)) if i % GIF_SKIP == 0]  # 4장 중 1장만, 화면 크기로
    except Exception as e:  # 실패
        print(f"GIF {name} 읽기 실패: {e}", flush=True)  # 로그
        gif_cache[name] = []  # 빈 목록 → 눈 그림으로 대신


def read_state() -> tuple:  # 상황 파일 읽기 → (상황, 몇 초만 보여 줄지 또는 None, 그다음 상황)
    try:  # 파일이 없을 수 있으니
        parts = open(STATE_FILE).read().split()  # 예: ["fire", "4", "search"]
    except OSError:  # 없음
        return "idle", None, "idle"  # 기본
    if len(parts) >= 3:  # 잠깐 보여 주고 돌아가기
        return parts[0], float(parts[1]), parts[2]  # 상황, 초, 다음
    return (parts[0] if parts else "idle"), None, "idle"  # 계속 보여 주기


lcd = LCD()  # LCD 준비 (백라이트 켜짐)
state, until, after, stamp, t0 = "idle", None, "idle", None, time.monotonic()  # 지금 상황, 끝낼 시각, 다음 상황, 파일이 바뀐 시각, 상황이 시작된 시각
try:  # 끝나거나 멈출 때 꼭 정리
    while True:  # 계속
        tick = time.monotonic()  # 이번 장면을 그리기 시작한 시각
        try:  # 파일이 바뀌었는지
            m = os.path.getmtime(STATE_FILE)  # 바뀐 시각
        except OSError:  # 파일 없음
            m = None  # 없음
        if m != stamp:  # 서버가 새 상황을 씀
            stamp = m  # 기억
            state, seconds, after = read_state()  # 읽기
            until, t0 = (tick + seconds if seconds else None), tick  # 끝낼 시각 · 시작 시각
        if until is not None and tick >= until:  # 잠깐 보여 주기가 끝남
            state, until, t0 = after, None, tick  # 다음 상황으로
        t = tick - t0  # 이 상황이 시작된 뒤 지난 시간
        frame = None  # 이번에 보여 줄 그림
        if state in GIFS:  # 표정 GIF
            name = GIFS[state]  # GIF 이름
            if name not in gif_cache:  # 아직 안 읽었으면
                gif_cache[name] = None  # 읽는 중 표시
                threading.Thread(target=load_gif, args=(name,), daemon=True).start()  # 뒤에서 읽기
            frames = gif_cache[name]  # 장면들 (읽는 중이면 None)
            if frames:  # 다 읽었으면
                frame = frames[int(t * FPS) % len(frames)]  # 차례대로
        if frame is None:  # 직접 그리는 화면 (또는 GIF 를 읽는 중)
            frame = Image.new("RGB", (W, H))  # 빈 그림
            DRAW.get(state, draw_face)(ImageDraw.Draw(frame), t)  # 그리기 (모르는 상황이면 눈)
        lcd.img_show(frame)  # LCD 로 보내기
        time.sleep(max(0.02, 1.0 / FPS - (time.monotonic() - tick)))  # 초당 FPS 번 (그리는 데 걸린 시간만큼 덜 쉼)
finally:  # 끝나거나 멈출 때
    lcd.clear()  # 화면 지우기
    lcd.close()  # SPI · 핀 정리
