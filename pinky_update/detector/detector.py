"""HotPinky-119 요구조자 · 화재 감지 서버 (YOLO)

로봇 카메라 영상을 받아 YOLO 모델 2개로
- 요구조자 모델: Emergency(쓰러진 사람) / Normal(서 있는 사람)
- 화재 모델: fire(불꽃)
- 핑키 모델: pinky(핑키프로 로봇) — 다른 로봇을 알아보기 (models/pinky_v1.pt, 없으면 건너뜀)
을 찾고, 박스를 그린 영상(MJPEG)과 감지 결과(JSON)를 내보낸다.

18단계: 자동 발견 보고 (기본 pinky1)
- 보는 사람이 없어도 계속 감지하고, 같은 종류가 REPORT_STREAK 장 연속 보이면
  관제 서버 POST /robots/<id>/sightings 로 보냄 → 관제 서버가 로봇 위치로 지도 좌표를 계산해서 등록
- 켜기/끄기: POST /robots/<id>/report {"enabled": true}  (처음 값: 환경변수 AUTO_REPORT_ROBOTS=pinky1)

관제 서버(:8000)와 따로 도는 이유
- 관제 서버는 ROS 쪽 numpy · OpenCV 를 쓰는데, ultralytics 가 다른 버전을 깔면 충돌할 수 있음
- 관제 서버 코드를 고칠 때마다(--reload) 모델을 다시 올리지 않아도 됨

실행: cd detector && .venv/bin/uvicorn detector:app --port 8001
"""
import asyncio  # 영상 보내는 사이 기다리기 (브라우저가 끊으면 바로 멈춤)
import math  # 아랫변 각도 계산 (tan, atan)
import os  # 환경변수 (모델 경로, 관제 서버 주소)
import threading  # 로봇마다 감지 작업을 따로 돌리는 스레드
import time  # 시각 · 대기
from pathlib import Path  # 파일 경로

import cv2  # 영상 읽기 · JPEG 만들기
import requests  # 관제 서버에 카메라 주소 묻기
from fastapi import FastAPI, HTTPException  # 웹 서버, HTTP 에러
from pydantic import BaseModel  # 18단계: 자동 보고 켜기/끄기 요청 모양
from fastapi.middleware.cors import CORSMiddleware  # 대시보드 브라우저가 직접 부를 수 있게 허용
from fastapi.responses import StreamingResponse  # 끝없이 이어 보내는 응답 (영상)
from ultralytics import YOLO  # YOLO 모델

API_URL = os.environ.get("PINKY_API_URL", "http://127.0.0.1:8000")  # 관제 서버 주소
MODELS_DIR = Path(__file__).parent / "models"  # 모델 파일이 있는 폴더
MODEL_PATH = os.environ.get("YOLO_MODEL", str(MODELS_DIR / "emergency_v1.pt"))  # 요구조자 모델 파일
FIRE_MODEL_PATH = os.environ.get("YOLO_FIRE_MODEL", str(MODELS_DIR / "fire_v1.pt"))  # 화재 모델 파일 (없으면 화재 감지 없이 동작)
PINKY_MODEL_PATH = os.environ.get("YOLO_PINKY_MODEL", str(MODELS_DIR / "pinky_v1.pt"))  # 핑키프로 모델 파일 (없으면 핑키 감지 없이 동작)
CONF = float(os.environ.get("YOLO_CONF", "0.5"))  # 이 신뢰도 이상만 박스로 인정
IDLE_STOP = 10  # 이 시간(초) 동안 아무도 안 보면 감지 멈춤 (CPU 아끼기)
ROBOT_IDS = ("pinky1", "pinky2")  # 감지할 수 있는 로봇
AUTO_REPORT_ROBOTS = {r for r in os.environ.get("AUTO_REPORT_ROBOTS", "pinky1").split(",") if r}  # 18단계: 처음부터 자동 보고할 로봇 (탐사 로봇)
PERSON_LABELS = set(os.environ.get("PERSON_LABELS", "Emergency").split(","))  # 요구조자로 보는 이름표 (Normal = 서 있는 사람은 제외)
FIRE_LABELS = set(os.environ.get("FIRE_LABELS", "fire").split(","))  # 화재로 보는 이름표
PINKY_LABELS = set(os.environ.get("PINKY_LABELS", "pinky").split(","))  # 핑키프로(로봇)로 보는 이름표 — 자동 보고에는 안 씀
REPORT_STREAK = int(os.environ.get("REPORT_STREAK", "3"))  # 몇 장 연속 보여야 보고할지 (잘못 본 것 거르기)
REPORT_INTERVAL = float(os.environ.get("REPORT_INTERVAL", "1.0"))  # 같은 종류는 이 시간[초]에 한 번만 보고 (관제 서버가 0.5 m 안은 합침)
CAMERA_HFOV = float(os.environ.get("CAMERA_HFOV", "62")) * 3.14159265 / 180  # 카메라 가로 시야각 [rad] (박스 위치 → 물체 방향)
COLORS = {"Emergency": (60, 60, 255), "Normal": (120, 200, 80), "fire": (0, 140, 255), "pinky": (180, 105, 255)}  # 박스 색 (BGR): 빨강 / 초록 / 주황 / 분홍

models = [YOLO(MODEL_PATH)]  # 모델 올리기 (서버 시작할 때 한 번): 요구조자 모델은 꼭 있어야 함
for _name, _path in (("화재", FIRE_MODEL_PATH), ("핑키", PINKY_MODEL_PATH)):  # 있으면 쓰는 모델들
    if Path(_path).is_file():  # 모델 파일이 있으면
        models.append(YOLO(_path))  # 같이 올림 → 한 장면에 모델들을 차례로 돌림
    else:  # 없으면
        print(f"[감지] {_name} 모델이 없어서 {_name} 감지 없이 해요: {_path}")  # 안내만 하고 계속
model_lock = threading.Lock()  # 두 로봇 스레드가 모델을 동시에 쓰지 않게


def camera_url(robot_id: str) -> str | None:  # 대시보드가 보여 주는 것과 같은 카메라 영상 주소
    try:  # 관제 서버가 꺼져 있을 수 있으니
        setup = requests.get(f"{API_URL}/robots/{robot_id}/setup", timeout=2).json()  # 블루투스로 읽은 설정
    except requests.RequestException:  # 연결 실패
        return None  # 모름
    if setup.get("camera_on") and setup.get("camera_url"):  # 실물 카메라 스트리머가 켜져 있으면
        return setup["camera_url"] + "/stream"  # 핑키 MJPEG
    return f"{API_URL}/robots/{robot_id}/camera"  # 아니면 관제 서버의 ROS 카메라 MJPEG


def draw(frame, boxes):  # 박스 + 이름 + 신뢰도 그리기
    for b in boxes:  # 감지된 것마다
        x1, y1, x2, y2 = b["box"]  # 왼쪽 위 / 오른쪽 아래
        color = COLORS.get(b["label"], (255, 105, 180))  # 클래스별 색
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)  # 박스
        text = f'{b["label"]} {b["conf"]:.2f}'  # 예: Emergency 0.97
        (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)  # 글자 크기
        top = max(y1 - h - 8, 0)  # 글자 배경 위치 (화면 위로 안 나가게)
        cv2.rectangle(frame, (x1, top), (x1 + w + 8, top + h + 8), color, -1)  # 글자 배경
        cv2.putText(frame, text, (x1 + 4, top + h + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)  # 흰 글자
    return frame  # 그린 그림


class Worker:  # 로봇 1대의 감지 작업: 영상 읽기 → YOLO → 결과 보관
    def __init__(self, robot_id: str):  # 처음 만들 때
        self.robot_id = robot_id  # 어느 로봇인지
        self.jpeg = None  # 박스를 그린 최신 JPEG
        self.boxes = []  # 최신 감지 결과
        self.size = None  # 19단계: 장면 크기 [가로, 세로] 픽셀 (관제 서버가 박스로 방향 계산)
        self.fps = 0.0  # 초당 처리 장수
        self.updated = 0.0  # 마지막 처리 시각
        self.error = "시작 중"  # 문제가 있으면 이유 (없으면 None)
        self.last_view = time.time()  # 마지막으로 누가 본 시각
        self.thread = None  # 작업 스레드
        self.latest = None  # 18단계: 읽기 스레드가 넣어 둔 가장 최근 장면 (처리하면 None)
        self.reading = False  # 18단계: 읽기 스레드가 도는지
        self.lock = threading.Lock()  # 스레드 시작이 겹치지 않게
        self.auto_report = robot_id in AUTO_REPORT_ROBOTS  # 18단계: 자동 보고 중인지 (켜져 있으면 보는 사람이 없어도 계속 감지)
        self.streak = {"person": 0, "fire": 0}  # 18단계: 종류마다 연속으로 보인 장 수
        self.last_sent = {"person": 0.0, "fire": 0.0}  # 18단계: 종류마다 마지막 보고 시각
        self.report_note = None  # 18단계: 마지막 보고 결과 (화면 표시용)

    def touch(self):  # 누가 영상이나 결과를 보면 호출 → 스레드가 없으면 시작
        self.last_view = time.time()  # 본 시각 갱신
        with self.lock:  # 동시에 두 번 시작하지 않게
            if self.thread is None or not self.thread.is_alive():  # 안 돌고 있으면
                self.thread = threading.Thread(target=self.run, daemon=True)  # 서버가 꺼지면 같이 꺼지는 스레드
                self.thread.start()  # 시작

    def run(self):  # 스레드 본체
        cap = None  # 영상 연결
        while self.auto_report or time.time() - self.last_view < IDLE_STOP:  # 누가 보는 동안만 (18단계: 자동 보고 중이면 계속)
            if cap is None:  # 연결이 없으면
                url = camera_url(self.robot_id)  # 카메라 주소
                cap = cv2.VideoCapture(url) if url else None  # MJPEG 연결 (FFmpeg)
                if cap is None or not cap.isOpened():  # 실패
                    self.error = "카메라 영상에 연결할 수 없어요"  # 이유
                    cap = None  # 다음에 다시
                    time.sleep(2)  # 잠깐 쉬고 재시도
                    continue  # 처음으로
                self.latest, self.reading = None, True  # 최신 장면 칸 비우기, 읽기 중
                threading.Thread(target=self.reader, args=(cap,), daemon=True).start()  # 18단계: 영상은 따로 계속 읽음 (아래 참고)
            frame, self.latest = self.latest, None  # 가장 최근 장면 꺼내기 (같은 장면을 두 번 처리하지 않게 비움)
            if frame is None:  # 아직 새 장면이 없으면
                if not self.reading:  # 읽기 스레드가 끝났으면 (끊김)
                    self.error = "카메라 영상이 끊겼어요"  # 이유
                    cap.release()  # 정리
                    cap = None  # 다시 연결
                    time.sleep(1)  # 잠깐 쉬기
                else:  # 읽는 중이면
                    time.sleep(0.02)  # 잠깐 기다림
                continue  # 처음으로
            boxes = []  # 이번 장면에서 찾은 것들 (두 모델 결과를 합침)
            with model_lock:  # 모델은 한 번에 하나씩
                for m in models:  # 요구조자 모델 → 화재 모델 → 핑키 모델 순서로
                    result = m.predict(frame, conf=CONF, verbose=False)[0]  # YOLO 감지
                    boxes += [  # 결과를 단순한 dict 로 바꿔 이어 붙임
                        {
                            "label": m.names[int(b.cls)],  # 클래스 이름 (그 모델의 이름표)
                            "conf": round(float(b.conf), 3),  # 신뢰도
                            "box": [int(v) for v in b.xyxy[0].tolist()],  # 픽셀 좌표 x1, y1, x2, y2
                        }
                        for b in result.boxes  # 감지된 박스마다
                    ]  # 목록 끝
            ok, buf = cv2.imencode(".jpg", draw(frame, boxes), [cv2.IMWRITE_JPEG_QUALITY, 75])  # 박스 그려서 JPEG
            self.jpeg, self.boxes, self.error = buf.tobytes(), boxes, None  # 최신 결과 저장
            self.size = [frame.shape[1], frame.shape[0]]  # 19단계: 장면 크기
            if self.auto_report:  # 18단계: 자동 보고 중이면
                self.report(boxes, frame.shape[1], frame.shape[0])  # 연속으로 보이면 관제 서버에 보고 (가로 · 세로 크기)
            now = time.time()  # 지금
            self.fps = 0.8 * self.fps + 0.2 / max(now - self.updated, 1e-3) if self.updated else 0.0  # 부드럽게 평균낸 fps
            self.updated = now  # 처리 시각
        if cap is not None:  # 아무도 안 보면
            self.reading = False  # 읽기 스레드도 멈춤
            time.sleep(0.2)  # 읽던 한 장이 끝날 시간
            cap.release()  # 카메라 연결 정리
        self.error = "대기 중 (보는 사람이 없음)"  # 상태


    def reader(self, cap):  # 18단계: 영상을 쉬지 않고 읽어서 가장 최근 장면 1장만 보관
        # 왜: MJPEG 은 초당 15장 이상 오는데 YOLO 는 1~3장만 처리 → 한 장씩 읽으면 못 읽은 장면이 쌓여서 몇 분 전 장면을 보게 됨
        while self.reading:  # 감지가 도는 동안
            ok, frame = cap.read()  # 한 장 읽기
            if not ok:  # 끊김
                break  # 끝 (run 이 다시 연결)
            self.latest = frame  # 덮어쓰기 (처리 못 한 옛 장면은 버림)
        self.reading = False  # 끝났다고 알림

    def report(self, boxes, width: int, height: int):  # 18단계: 같은 종류가 REPORT_STREAK 장 연속 보이면 관제 서버에 보고
        for kind, labels in (("person", PERSON_LABELS), ("fire", FIRE_LABELS)):  # 종류마다
            found = [b for b in boxes if b["label"] in labels]  # 그 종류 박스들
            self.streak[kind] = self.streak[kind] + 1 if found else 0  # 연속 장 수 (안 보이면 0 부터)
            now = time.time()  # 지금
            if self.streak[kind] < REPORT_STREAK or now - self.last_sent[kind] < REPORT_INTERVAL:  # 아직 덜 봤거나 방금 보냈으면
                continue  # 다음 종류
            best = max(found, key=lambda b: b["conf"])  # 가장 확실한 박스
            cx = (best["box"][0] + best["box"][2]) / 2  # 박스 가운데 x [픽셀]
            bearing = (0.5 - cx / width) * CAMERA_HFOV  # 화면 가운데 = 0, 왼쪽 = + (지도 각도와 같은 방향)
            tan_v = math.tan(CAMERA_HFOV / 2) * height / width  # 세로 시야각 절반의 tan (화면 비율로 계산)
            below = math.atan((best["box"][3] / height - 0.5) * 2 * tan_v)  # 박스 아랫변(물체가 바닥에 닿은 곳)이 화면 가운데보다 아래로 몇 rad (+ 아래) → 관제 서버가 바닥까지 거리 계산
            self.last_sent[kind] = now  # 보낸 시각
            try:  # 관제 서버가 꺼져 있을 수 있으니
                r = requests.post(  # 보고
                    f"{API_URL}/robots/{self.robot_id}/sightings",  # 관제 서버
                    json={"kind": kind, "confidence": best["conf"], "bearing": round(bearing, 3), "below": round(below, 4)},  # 종류 · 신뢰도 · 방향 · 아랫변 각도
                    timeout=2,  # 오래 기다리지 않음 (감지가 멈추니까)
                )  # 요청 끝
                if r.status_code == 200:  # 등록 · 합침
                    f = r.json()  # 발견 지점
                    self.report_note = f'#{f["id"]} {kind} ({f["position"]["x"]:.2f}, {f["position"]["y"]:.2f}) · {f["seen_count"]}번 봄'  # 예: #2 fire (0.81, -0.32) · 5번 봄
                else:  # 409 (위치 모름) 등
                    self.report_note = f'보고 실패: {r.json().get("detail", r.status_code)}'  # 이유
            except (requests.RequestException, ValueError) as e:  # 연결 실패
                self.report_note = f"보고 실패: {e}"  # 이유


workers = {rid: Worker(rid) for rid in ROBOT_IDS}  # 로봇마다 작업 1개
for _w in workers.values():  # 18단계: 자동 보고 로봇은 서버를 켜자마자 감지 시작
    if _w.auto_report:  # 자동 보고면
        _w.touch()  # 시작

app = FastAPI(title="HotPinky-119 요구조자 · 화재 감지 (YOLO)")  # 웹 서버
app.add_middleware(  # 대시보드(:8501) 브라우저에서 직접 부를 수 있게
    CORSMiddleware,  # CORS 허용 미들웨어
    allow_origin_regex=r"http://(localhost|127\.0\.0\.1)(:\d+)?",  # 내 PC 에서 연 페이지만
    allow_methods=["GET"],  # 읽기만
)  # 미들웨어 끝


def worker_or_404(robot_id: str) -> Worker:  # 없는 로봇이면 404
    if robot_id not in workers:  # 모르는 로봇
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404
    return workers[robot_id]  # 작업


@app.get("/health")  # GET /health: 서버와 모델 상태
def health():  # 확인용
    return {  # 모델 정보
        "status": "ok",  # 서버 정상
        "models": {Path(m.ckpt_path).name: m.names for m in models},  # 파일 이름 → 클래스 이름표
        "conf": CONF,  # 신뢰도 기준
    }  # 끝


@app.get("/robots/{robot_id}/detections")  # GET /robots/pinky1/detections: 최신 감지 결과
def detections(robot_id: str):  # 대시보드 글자 표시용
    w = worker_or_404(robot_id)  # 작업
    w.touch()  # 감지 시작 (안 돌고 있으면)
    fresh = time.time() - w.updated < 3  # 3초 안의 결과만 유효
    return {  # 결과
        "robot_id": robot_id,  # 로봇
        "running": fresh,  # 감지 중인지
        "error": w.error,  # 문제 (없으면 None)
        "fps": round(w.fps, 1),  # 초당 처리 장수
        "boxes": w.boxes if fresh else [],  # 감지된 것들
        "pinkies": [b for b in w.boxes if b["label"] in PINKY_LABELS] if fresh else [],  # 보이는 핑키프로 로봇들
        "size": w.size,  # 19단계: 장면 크기 [가로, 세로] (박스 위치 → 방향)
        "hfov": CAMERA_HFOV,  # 19단계: 카메라 가로 시야각 [rad]
        "updated": w.updated,  # 19단계: 마지막 처리 시각 (time.time, 같은 PC 라 관제 서버와 비교 가능)
        "auto_report": w.auto_report,  # 18단계: 자동 보고 중인지
        "report_note": w.report_note,  # 18단계: 마지막 보고 결과
    }  # 끝


class ReportMode(BaseModel):  # 18단계: 자동 보고 켜기/끄기 요청
    enabled: bool  # 켤지 끌지


@app.post("/robots/{robot_id}/report")  # POST /robots/pinky1/report: 자동 발견 보고 켜기/끄기
def set_report(robot_id: str, body: ReportMode):  # 대시보드 토글
    w = worker_or_404(robot_id)  # 작업
    w.auto_report = body.enabled  # 바꾸기
    w.streak = {"person": 0, "fire": 0}  # 연속 장 수 처음부터
    if body.enabled:  # 켜면
        w.touch()  # 감지 시작
    return {"robot_id": robot_id, "auto_report": w.auto_report}  # 결과


@app.get("/robots/{robot_id}/stream")  # GET /robots/pinky1/stream: 박스를 그린 MJPEG 영상
def stream(robot_id: str):  # <img src> 로 바로 볼 수 있음
    w = worker_or_404(robot_id)  # 작업

    async def frames():  # 영상 조각을 끝없이 만들어 보내기 (async: 브라우저가 끊으면 await 에서 바로 취소됨)
        last = None  # 마지막으로 보낸 장면
        while True:  # 브라우저가 연결을 끊을 때까지
            w.touch()  # 보고 있다고 알리기 (감지 계속)
            if w.jpeg is not None and w.jpeg is not last:  # 새 장면이 있으면
                last = w.jpeg  # 기억
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + last + b"\r\n"  # MJPEG 한 장
            await asyncio.sleep(0.05)  # 최대 20 fps

    return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame")  # MJPEG 응답
