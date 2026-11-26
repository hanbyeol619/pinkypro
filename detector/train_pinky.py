"""핑키프로(로봇) 인식 YOLO 모델 학습 → models/pinky_v1.pt

데이터: datasets/pinky/
  images/train, images/val   핑키 카메라 사진 (640x480)
  labels/train, labels/val   YOLO 라벨 (한 줄 = "0 cx cy w h", 0~1 비율, 클래스 0 = pinky)
  data.yaml                  클래스 이름표

사진 추가하는 법
1. 대시보드 📸 스크린샷 (data/screenshots/) 이나 핑키 카메라로 핑키프로를 여러 각도 · 거리에서 찍기
2. 라벨링 (Roboflow · labelImg · CVAT 등, YOLO 형식, 클래스 이름 pinky)
3. 사진은 images/train, 라벨(.txt, 사진과 같은 이름)은 labels/train 에 넣기 (5장 중 1장 정도는 val)
4. 학습 다시 하기

실행: cd detector && .venv/bin/python train_pinky.py            (CPU 로 몇 분 ~ 수십 분)
      .venv/bin/python train_pinky.py --epochs 150 --base yolo11n.pt
"""
import argparse  # 명령줄 옵션
import shutil  # 학습 결과 복사
from pathlib import Path  # 파일 경로

from ultralytics import YOLO  # YOLO 학습

HERE = Path(__file__).parent  # detector 폴더
DATA = HERE / "datasets" / "pinky" / "data.yaml"  # 데이터 설정
OUT = HERE / "models" / "pinky_v1.pt"  # 감지 서버가 읽는 모델 파일

ap = argparse.ArgumentParser(description="핑키프로 YOLO 학습")  # 옵션
ap.add_argument("--base", default="yolov8n.pt", help="시작 모델 (처음엔 인터넷에서 받음)")  # 작은 모델: CPU 에서도 빠름
ap.add_argument("--epochs", type=int, default=120, help="학습 횟수")  # 사진이 적어서 여러 번
ap.add_argument("--patience", type=int, default=0, help="이 횟수 동안 안 좋아지면 일찍 끝 (0 = 끝까지)")  # 검증 사진이 8장뿐이라 점수가 출렁여서 기본은 끝까지
ap.add_argument("--imgsz", type=int, default=640, help="학습 그림 크기")  # 핑키 카메라 640x480
ap.add_argument("--device", default="cpu", help="cpu 또는 0 (GPU)")  # 기본 CPU
args = ap.parse_args()  # 읽기

model = YOLO(args.base)  # COCO 로 미리 배운 모델에서 시작 (사진이 적어도 잘 배움)
model.train(  # 학습
    data=str(DATA),  # 데이터
    epochs=args.epochs,  # 횟수
    imgsz=args.imgsz,  # 크기
    device=args.device,  # 장치
    batch=8,  # 한 번에 8장 (CPU 메모리 아끼기)
    patience=args.patience or args.epochs,  # 일찍 끝내기 (0 이면 끝까지)
    fliplr=0.5,  # 좌우 뒤집기: 로봇은 좌우 대칭에 가까움
    degrees=5,  # 살짝 기울이기 (바닥이 기울어 보이는 장면)
    hsv_v=0.5,  # 밝기 바꾸기 (조명이 다른 곳)
    mosaic=1.0,  # 4장 섞기: 작은 로봇 · 화면 가장자리 로봇 연습
    project=str(HERE / "runs"),  # 결과 폴더
    name="pinky",  # runs/pinky
    exist_ok=True,  # 덮어쓰기
    plots=True,  # 그래프 저장
)  # 학습 끝
best = HERE / "runs" / "pinky" / "weights" / "last.pt"  # 끝까지 배운 모델 (검증 사진이 적어서 best 는 우연히 좋은 초반 모델이 뽑힐 수 있음)
shutil.copy(best, OUT)  # 감지 서버가 쓰는 자리로 복사
print(f"[학습] 끝: {OUT}  (감지 서버를 다시 켜면 핑키 감지가 같이 돌아요)")  # 안내
