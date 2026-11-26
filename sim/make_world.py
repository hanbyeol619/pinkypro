#!/usr/bin/env python3
"""HotPinky-119 시뮬레이션 준비 파일 만들기

sim/start_sim.sh 가 시뮬레이터를 켜기 전에 부른다. 만드는 것 (~/.cache/hotpinky_sim/):
  arena.world        경기장 + 촛불 + 요구조자 (worlds/hotpinky_arena.world.in 의 @자리@ 를 채움)
  pinky1.yaml        pinky1 물리 설정 (공식 mujoco.yaml 복사 + 시작 위치만 바꿈)
  pinky2.yaml        pinky2 물리 설정

촛불 · 요구조자 · 로봇 시작 위치를 바꾸려면 아래 CANDLES · PERSONS · SPAWN 만 고치면 된다.
"""
import math  # 각도 계산 (sin, cos, pi)
import sys  # 명령줄 인자 (공식 mujoco.yaml 경로)
from pathlib import Path  # 파일 경로

import yaml  # mujoco.yaml 읽고 쓰기

SIM_DIR = Path(__file__).resolve().parent  # 이 파일이 있는 sim/ 폴더
OUT = Path.home() / ".cache" / "hotpinky_sim"  # 만든 파일을 둘 곳 (git 에 안 올라감)

CANDLES = [(1.65, 1.6), (0.15, 1.6)]  # 촛불 위치 (x, y) m: 오른쪽 위 방 (아래 입구에서 정면), 왼쪽 위 방 (오른쪽에서 정면, 벽 쪽에 붙여서 방 안에 다닐 자리)
PERSONS = [(2.0, 0.75)]  # 요구조자(쓰러진 인형) 위치 (x, y) m: 오른쪽 가운데 통로 (왼쪽에서 정면, 촛불과 떨어진 곳)
SPAWN = {"pinky1": (0.3, 0.35), "pinky2": (1.85, 0.3)}  # 로봇 시작 위치 (x, y) m: 왼쪽 아래, 오른쪽 아래
LIDAR_SAMPLES = 720  # 라이다 한 바퀴 빔 수: 0.5° 간격 → 1.2 m 에서 빔 사이 1 cm (지도 한 칸 2 cm 보다 촘촘, 실물 RPLIDAR C1 은 약 500)

CARD_W, CARD_H = 0.088, 0.089  # 촛불 사진 판 크기 (m): 사진 205x207 픽셀, 촛대(약 8 cm)가 186 픽셀 → 1 픽셀 ≈ 0.43 mm
PERSON_W, PERSON_H = 0.14, 0.0704  # 요구조자 사진 판 크기 (m): 사진 332x167 픽셀 (실물 핑키 카메라로 찍은 쓰러진 인형, YOLO Emergency 0.99)


def card_sdf(name: str, x: float, y: float, image: str, w: float, h: float, collision: str) -> str:  # 사진 판 4장 모형 (촛불 · 요구조자 공통)
    texture = f"file://{SIM_DIR / 'textures' / image}"  # 사진 (절대 경로)
    z = h / 2 + 0.001  # 판 가운데 높이: 사진 아랫변이 바닥에 닿게
    cards = []  # 사진 판들
    for k in range(4):  # 0°, 90°, 180°, 270° 방향
        yaw = k * math.pi / 2  # 판이 바라보는 방향 (회전 각)
        nx, ny = math.sin(yaw), -math.cos(yaw)  # 판 앞면 방향 (yaw 0 이면 -Y 쪽)
        # 판 4장을 상자 모양(옆면)으로 배치: X 자로 겹치면 옆 판이 정면에서 세로 줄로 보여 사진을 가림 (YOLO 0.87 → 0.57)
        dx, dy = nx * w / 2, ny * w / 2  # 가운데에서 앞면 쪽으로 판 폭의 절반만큼 밀어냄
        cards.append(  # 세운 판: roll 90° 로 바닥 판을 세우고, yaw 로 돌림
            f'<visual name="card{k}"><pose>{dx:.4f} {dy:.4f} {z} {math.pi / 2:.6f} 0 {yaw:.6f}</pose>'
            f"<geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry>"
            f"<material><pbr><metal><albedo_map>{texture}</albedo_map></metal></pbr></material></visual>"
        )
    return (  # 모델 하나
        f'<model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 0</pose><link name="link">'
        + collision  # 라이다가 장애물로 보게
        + "".join(cards)  # 사진 판 4장
        + "</link></model>"
    )


def candle_sdf(i: int, x: float, y: float) -> str:  # 촛불 1개 = 라이다용 원기둥 + 사방에서 보이는 사진 판 4장
    collision = (
        '<collision name="c"><pose>0 0 0.025 0 0 0</pose>'  # 촛대 높이 5 cm 의 가운데
        "<geometry><cylinder><radius>0.04</radius><length>0.05</length></cylinder></geometry></collision>"  # 원기둥
    )
    return card_sdf(f"candle{i}", x, y, "candle.png", CARD_W, CARD_H, collision)  # 모형


def person_sdf(i: int, x: float, y: float) -> str:  # 요구조자 1명 = 라이다용 상자 + 사방에서 보이는 쓰러진 인형 사진 판 4장
    collision = (
        f'<collision name="c"><pose>0 0 0.03 0 0 0</pose>'  # 높이 6 cm 의 가운데
        f"<geometry><box><size>{PERSON_W - 0.02} {PERSON_W - 0.02} 0.06</size></box></geometry></collision>"  # 판 안쪽 상자
    )
    return card_sdf(f"person{i}", x, y, "person.png", PERSON_W, PERSON_H, collision)  # 모형


def main():
    official = Path(sys.argv[1])  # 공식 pinky_mujoco 의 config/mujoco.yaml
    OUT.mkdir(parents=True, exist_ok=True)  # 폴더 만들기

    template = (SIM_DIR / "worlds" / "hotpinky_arena.world.in").read_text()  # 경기장 틀
    models = [candle_sdf(i + 1, x, y) for i, (x, y) in enumerate(CANDLES)]  # 촛불들
    models += [person_sdf(i + 1, x, y) for i, (x, y) in enumerate(PERSONS)]  # 요구조자들
    (OUT / "arena.world").write_text(template.replace("@CANDLES@", "\n    ".join(models)).replace("@SIM_DIR@", str(SIM_DIR)))  # 저장 (@CANDLES@ 자리에 모두)

    settings = yaml.safe_load(official.read_text())  # 공식 물리 설정
    for rid, (x, y) in SPAWN.items():  # 로봇마다
        settings["spawn"]["position"] = [x, y, settings["spawn"]["position"][2]]  # 시작 위치 바꿈 (높이는 그대로)
        settings["lidar"]["samples"] = LIDAR_SAMPLES  # 라이다 빔 수 (공식 360 → 720)
        (OUT / f"{rid}.yaml").write_text(yaml.safe_dump(settings, sort_keys=False))  # 저장
    print(f"[시뮬] 준비 파일 → {OUT}")  # 안내


if __name__ == "__main__":
    main()
