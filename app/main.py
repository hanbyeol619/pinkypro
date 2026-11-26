import asyncio  # 비동기 대기(asyncio.sleep)와 취소 예외(CancelledError), 영상 스트림에 사용
import math  # math.dist: 두 점 사이 거리 (가까운 화재 합치기)
import itertools  # 18단계: 발견 지점 번호 1, 2, 3 ... (지워도 번호가 겹치지 않게)
import json  # 로봇 설정을 파일에 저장 / 읽기
import re  # 지도 이름 검사 (경로 문자 막기)
import subprocess  # 예전 방식(PC 에서 돌리던 EKF) 프로세스 정리
import threading  # 18단계: 도착 조치(확인 → 음성 → 30초)를 ROS 스레드 밖에서 + 발견 지점 자물쇠
import os  # 환경변수 읽기 (로봇 IP 주소)
import time  # time.monotonic(): 탐색 시간 제한 · 목표 시간 제한
from contextlib import asynccontextmanager  # lifespan 을 "시작 → yield → 정리" 구조로 만들어 주는 데코레이터
from datetime import datetime  # 날짜·시간 타입 (updated_at 값을 만들 때 사용)
from pathlib import Path  # 파일 경로 다루기 (설정 저장 파일)

import requests  # 18단계: 감지 서버(:8001) 에 pinky2 카메라 감지 결과 묻기
from fastapi import FastAPI, HTTPException, status  # FastAPI 앱, HTTPException: HTTP 에러 응답용 예외, status: 상태 코드 상수
from fastapi.middleware.cors import CORSMiddleware  # 다른 주소(대시보드 8501) 의 브라우저가 이 서버를 직접 부를 수 있게 허용
from fastapi.responses import Response, StreamingResponse  # Response: 이미지 등 직접 만드는 응답 / StreamingResponse: 끝없이 이어 보내는 응답(영상)

from app.models import (  # models.py 에서 만든 데이터 모델들 (여러 줄이면 괄호로 묶음)
    FireCreate, FirePoint, FireStatus,  # 7단계: 화재 지점 입력 / 출력 / 진행 상태
    IncidentKind, Sighting,  # 18단계: 발견 종류 (화재 · 요구조자), 감지 서버의 발견 보고
    Point, Pose, RobotRole, RobotState, RobotStatus,  # 2단계: 로봇 상태 (19단계: Point = 대략 위치 비교용)
    SetupCamera, SetupDomain, SetupTarget, SetupWifi,  # 9단계: 블루투스 로봇 설정 요청
    CmdVel, ManualMode,  # 11단계: 수동 조작
    MapSave,  # 15단계: SLAM 지도 저장
    MapLoad,  # 16단계: 저장된 지도 불러오기
    NavGoal,  # 16단계: Nav2 목표
    NavPoint,  # 17단계: 지도에 찍은 포인트
)  # import 끝
from app.ros_bridge import start_bridge, stop_bridge  # 6단계: ROS2 카메라 노드 시작 / 정리
from app.ble_setup import BleError, scan_devices, send_command  # 9단계: 핑키 블루투스 설정
from app import robot_shell  # 10단계: 핑키 터미널 원격 실행 (bringup 시작 / 정지)
from app import map_clean  # 탐색이 끝난 지도 자동으로 다듬기 (공유 지도 후보)
from app import voice  # 18단계: 노트북 스피커 안내 음성


WATCH_SECONDS = 10.0  # [s] 로봇을 확인하는 간격


async def robot_watch():  # 서버가 켜져 있는 동안: 로봇이 (다시) 연결되면 필요한 것들을 켜 줌 — 카메라 스트리머 · LCD 화면 · EKF
    if SIM:  # 시뮬레이션은 핑키 터미널이 없음
        return  # 안 함
    seen: dict[str, bool] = {}  # 로봇 id → 지난번에 연결됐는지 (바뀔 때만 로그)
    while True:  # 계속
        for rid in ROBOTS:  # 로봇마다
            ip = ROBOT_IPS.get(rid)  # IP
            if not ip:  # 모르면
                continue  # 다음
            try:  # 꺼져 있는 로봇도 있으니
                on = await robot_shell.status(ip)  # 켜져 있는 것들 (핑키 터미널로 한 번에 확인)
                if "camera" not in on:  # 카메라 스트리머가 꺼져 있으면 (핑키를 다시 켠 직후)
                    await robot_shell.camera_start(ip)  # 켜기 → 대시보드 카메라 · YOLO 감지가 바로 나옴
                    print(f"[카메라] {rid} 스트리머를 켰어요")  # 로그
                if "lcd" not in on:  # LCD 화면이 꺼져 있으면
                    await robot_shell.lcd_set(ip, "idle")  # 기본 표정으로 켜기
                if robot_shell.EKF and "bringup" in on and "ekf" not in on:  # bringup 은 켜져 있는데 EKF 가 없으면
                    await robot_shell.ekf_start(ip, calib(rid, "ekf_imu", True))  # EKF 켜기 (odom → base_footprint TF)
                    print(f"[EKF] {rid} 핑키 안에서 시작")  # 로그
                if not seen.get(rid):  # 방금 연결됨
                    print(f"[로봇] {rid} 연결됨 (카메라 · LCD · EKF 확인 끝)")  # 로그
                seen[rid] = True  # 기억
            except robot_shell.ShellError as e:  # 연결 실패 (꺼져 있음)
                if seen.get(rid, True):  # 방금 끊겼거나 처음부터 꺼져 있으면 한 번만
                    print(f"[로봇] {rid} 에 연결할 수 없어요 (켜지면 카메라 · LCD · EKF 를 자동으로 켜요): {e}")  # 로그
                seen[rid] = False  # 기억
        await asyncio.sleep(WATCH_SECONDS)  # 다음 확인까지


def lcd(robot_id: str, state: str):  # 로봇 LCD 화면 바꾸기 (기다리지 않음, 스레드 · 이벤트 루프 어디서 불러도 됨). state: "search" 또는 "fire 4 search" (robot_scripts/lcd_show.py)
    ip = ROBOT_IPS.get(robot_id)  # IP
    if SIM or not ip or not hasattr(app.state, "loop"):  # 시뮬레이션 · IP 모름 · 서버 준비 전
        return  # 안 함

    async def job():  # 서버 이벤트 루프에서 실행
        try:  # LCD 는 없어도 임무는 계속
            await robot_shell.lcd_set(ip, state)  # 화면 바꾸기
        except robot_shell.ShellError as e:  # 연결 실패
            print(f"[LCD] {robot_id} {state} 실패: {e}")  # 로그

    asyncio.run_coroutine_threadsafe(job(), app.state.loop)  # 맡기고 바로 돌아옴


@asynccontextmanager  # 아래 함수를 FastAPI 가 요구하는 lifespan 형식으로 만듦
async def lifespan(app: FastAPI):  # 서버 수명 주기: yield 위 = 시작할 때, yield 아래 = 꺼질 때
    setup_dds()  # ROS 통신 방식 설정 (rclpy.init 전에 해야 적용됨)
    subprocess.run(["pkill", "-f", "ekf_node .*__node:=hotpinky_ekf_d"], capture_output=True)  # 예전 방식(PC 에서 돌리던 EKF) 이 남아 있으면 끔 (핑키 안의 EKF 와 odom TF 가 겹침)
    app.state.loop = asyncio.get_running_loop()  # 서버의 이벤트 루프 (스레드에서 핑키 명령을 보낼 때 여기에 맡김: play_effect)
    ekf_task = asyncio.create_task(robot_watch())  # 로봇이 연결되면 카메라 · LCD · EKF 켜기 (10초마다 확인, 서버 시작은 안 기다림)
    app.state.bridges = {rid: start_bridge(robot_domain(rid)) for rid in ROBOTS}  # 로봇마다 자기 도메인에 ROS2 노드 + spin 스레드 시작 → {로봇 id: (노드, 실행기)}
    for rid, h in HOMES.items():  # 19단계: 저장해 둔 홈을 지도 그림에 표시
        if rid in app.state.bridges:  # 아는 로봇이면
            app.state.bridges[rid][0].home = (h["x"], h["y"], h["theta"])  # 🏠
    for rid, robot in ROBOTS.items():  # 18단계: 출동 로봇(pinky2) 은 포인트에 도착하면 조치 (확인 → 음성 → 30초)
        if robot.role == RobotRole.FIREFIGHTER:  # 출동 · 진화 로봇
            app.state.bridges[rid][0].on_point_event = lambda p, event, rid=rid: on_point_event(rid, p, event)  # rid=rid: 반복문 변수 고정
    yield  # 여기서 서버가 요청을 받으며 동작 (꺼질 때까지 멈춰 있음)
    ekf_task.cancel()  # 로봇 지켜보기 그만
    await robot_shell.close_all()  # 열어 둔 핑키 터미널 닫기 (--reload 로 다시 시작할 때마다 핑키에 bash 가 쌓이지 않게)
    for node, executor in app.state.bridges.values():  # 로봇마다
        stop_bridge(node, executor)  # 서버 종료 시 ROS2 정리


app = FastAPI(title="HotPinky-119 관제 서버", lifespan=lifespan)  # 앱 객체, lifespan 을 등록 (그래서 lifespan 이 위에 먼저 정의돼 있어야 함)
app.add_middleware(  # 11단계: 대시보드 조작 패드(브라우저 JS) 가 이 서버에 직접 속도 명령을 보내려면 필요
    CORSMiddleware,  # CORS: 다른 주소의 웹페이지가 요청해도 되는지 브라우저에 알려 주는 규칙
    allow_origin_regex=r"http://(localhost|127\.0\.0\.1)(:\d+)?",  # 내 PC 에서 연 페이지만 허용 (다른 컴퓨터의 웹페이지는 차단)
    allow_methods=["*"],  # GET, POST 등 모두
    allow_headers=["*"],  # Content-Type 등 모두
)  # 미들웨어 끝

# 가상 로봇 데이터 (6단계에서 실제 ROS2 데이터로 교체)
ROBOTS = {  # 로봇 id → 상태, dict 로 두면 id 로 바로 찾을 수 있다 (3단계에서 사용)
    "pinky1": RobotStatus(  # 탐사 로봇의 상태 객체 생성 (이때 Pydantic 검증이 실행됨)
        id="pinky1", role=RobotRole.EXPLORER, connected=True,  # 이름, 역할(탐사·화재 탐지), 연결됨
        state=RobotState.IDLE, battery=87.0,  # 상태(대기), 배터리 87%
        pose=Pose(x=0.0, y=0.0, theta=0.0), updated_at=datetime.now(),  # 위치(원점), 갱신 시각(지금)
    ),  # pinky1 끝
    "pinky2": RobotStatus(  # 소화 로봇의 상태 객체 생성
        id="pinky2", role=RobotRole.FIREFIGHTER, connected=True,  # 이름, 역할(출동·진화), 연결됨
        state=RobotState.IDLE, battery=64.5,  # 상태(대기, 출동 전), 배터리 64.5%
        pose=Pose(x=1.2, y=-0.4, theta=1.57), updated_at=datetime.now(),  # 위치, 방향 1.57 rad ≈ 90°
    ),  # pinky2 끝
}  # ROBOTS 끝

FIRES: list[FirePoint] = []  # 화재 지점 저장소 (메모리, 서버를 끄면 사라짐)
FIRES_LOCK = threading.RLock()  # 18단계: 여러 스레드(API · 도착 조치)가 동시에 고치지 않게 (RLock: 같은 스레드는 다시 잡아도 됨)
FIRE_SEQ = itertools.count(1)  # 18단계: 지점 번호 1, 2, 3 ...
MERGE_DISTANCE = 0.5  # 이 거리[m] 안의 진행 중인 화재는 같은 불로 보고 합침
ROBOT_IPS = {  # 로봇 id → IP 주소 (서버를 켤 때 환경변수로 넣음, 없으면 None)
    "pinky1": os.environ.get("PINKY1_IP"),  # 예: PINKY1_IP=192.168.204.77
    "pinky2": os.environ.get("PINKY2_IP"),  # pinky2 는 나중에 연결
}  # ROBOT_IPS 끝
ROS_TOPICS = ["/odom", "/scan"]  # 로봇이 켜져 있으면 보여야 하는 토픽 (바퀴 · 라이다), 카메라는 ROS 토픽이 아니라 HTTP(:5000) 라서 따로 확인


@app.get("/")  # GET / 요청을 아래 함수가 처리
def root():  # 함수 이름은 Swagger 에서 "Root" 로 표시
    """서버 소개"""  # docstring → Swagger 설명
    return {"message": "HotPinky-119 관제 서버"}  # dict 를 반환하면 JSON 으로 응답


@app.get("/health")  # GET /health 요청을 아래 함수가 처리
def health():  # 서버 생존 확인용 (대시보드·로봇이 서버가 켜져 있는지 확인할 때 사용)
    """서버가 살아있는지 확인"""  # docstring → Swagger 설명
    return {"status": "ok"}  # 응답이 오면 살아 있는 것


@app.get("/robots", response_model=list[RobotStatus])  # GET /robots, 응답은 RobotStatus 의 리스트
def list_robots():  # 모든 로봇 상태 조회
    """모든 로봇의 현재 상태 (ROS 로 받은 실제 위치 · 배터리)"""  # docstring → Swagger 설명
    return [live_status(rid) for rid in ROBOTS]  # 로봇마다 실제 값으로 채운 상태


def live_status(robot_id: str) -> RobotStatus:  # 기본 정보(역할·상태) + ROS 실시간 값(위치·배터리·연결)
    base = ROBOTS[robot_id]  # 기본 정보
    live = app.state.bridges[robot_id][0].get_live()  # 그 로봇 도메인 노드에서 실시간 값
    pose = live["pose"]  # (x, y, theta) 또는 None
    return base.model_copy(update={  # 기본 정보를 복사하면서 아래 값만 바꿈 (원본은 그대로)
        "connected": live["alive"],  # 위치·라이다가 3초 안에 왔으면 True
        "battery": live["battery"],  # 실제 배터리 [%], 모르면 None (화면에 —)
        "pose": Pose(x=pose[0], y=pose[1], theta=pose[2]) if pose else None,  # 실제 위치 (odom 기준), 모르면 None
        "updated_at": datetime.now() if live["alive"] else base.updated_at,  # 연결돼 있으면 지금 시각
    })  # model_copy 끝


@app.get("/robots/{robot_id}", response_model=RobotStatus)  # GET /robots/pinky1 처럼 {robot_id} 자리에 로봇 이름이 들어옴
def get_robot(robot_id: str):  # 매개변수 이름이 {robot_id} 와 같아서 FastAPI 가 주소의 값을 넣어 줌
    """로봇 한 대의 현재 상태"""  # docstring → Swagger 설명
    if robot_id not in ROBOTS:  # 그런 로봇이 없으면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404 응답을 보내고 함수 종료
    return live_status(robot_id)  # 실제 값으로 채운 상태를 반환 (200 OK)


# ----------------------------------------------------------------- 7단계: 화재 지점
ACTIVE_FIRE = (FireStatus.DETECTED, FireStatus.ASSIGNED, FireStatus.EXTINGUISHING)  # 아직 꺼지지 않은 상태들 (튜플)


def find_nearby_fire(position, kind: IncidentKind = IncidentKind.FIRE):  # 새 보고 위치 근처의 같은 종류 지점 찾기 (없으면 None)
    for fire in FIRES:  # 등록된 지점을 하나씩 확인
        if fire.kind == kind:  # 다른 종류는 비교하지 않음. 18단계: 끝난 지점도 비교 (끝난 뒤에도 pinky1 이 같은 것을 보면 새 지점이 계속 생겨서 출동이 끝나지 않음 → 다시 하려면 🧹 지우기)
            d = math.dist((fire.position.x, fire.position.y), (position.x, position.y))  # 두 점 사이 직선거리 [m]
            if d <= MERGE_DISTANCE:  # 0.5 m 안이면 같은 불
                return fire  # 기존 화재 지점 반환
    return None  # 근처에 없음 → 새 화재


def register_incident(body: FireCreate, verified: bool = False) -> tuple[FirePoint, bool]:  # 발견 지점 등록 (가까운 같은 종류가 있으면 합침) → (지점, 새로 만들었는지), verified: 가까이 가서 확인함 → 바로 출동 대상
    now = datetime.now()  # 지금 시각 (아래에서 여러 번 쓰려고 한 번만 구함)
    with FIRES_LOCK:  # 감지 서버가 빠르게 여러 번 보내도 같은 불이 두 번 생기지 않게
        fire = find_nearby_fire(body.position, body.kind)  # 같은 종류가 이미 있는지 확인
        created = fire is None  # 새로 만드는지
        if fire is not None:  # 이미 있으면 → 합치기
            fire.seen_count += 1  # 본 횟수 +1
            fire.last_seen = now  # 마지막으로 본 시각 갱신
            n = fire.seen_count  # 19단계: 위치는 본 위치들의 평균 (한 번 잘못 계산된 위치에 묶이지 않게)
            fire.position.x = round(fire.position.x + (body.position.x - fire.position.x) / n, 3)  # 평균 x
            fire.position.y = round(fire.position.y + (body.position.y - fire.position.y) / n, 3)  # 평균 y
            if body.confidence > fire.confidence:  # 더 확실하게 봤으면
                fire.confidence = body.confidence  # 가장 높은 신뢰도를 남김
                if body.view is not None:  # 18단계: 가장 잘 보인 자리를 pinky2 가 갈 곳으로
                    fire.view = body.view  # 본 위치 갱신
        else:  # 처음이면
            fire = FirePoint(  # 새 지점 = 입력값 + 서버가 정하는 값
                **body.model_dump(),  # robot_id, confidence, position, kind, view 를 인자로 펼침
                id=next(FIRE_SEQ),  # 번호 1, 2, 3 ... (모두 지워도 이어서)
                status=FireStatus.DETECTED,  # 처음 상태는 "발견"
                seen_count=1,  # 처음 본 것
                created_at=now,  # 발견 시각
                last_seen=now,  # 마지막으로 본 시각 = 발견 시각
            )  # FirePoint 생성 끝
            FIRES.append(fire)  # 저장소에 추가
        if verified:  # 19단계: 가까이 다가가서 확인한 것
            fire.seen_count = max(fire.seen_count, DISPATCH_MIN_SEEN)  # 한 번이어도 출동 기준을 넘김
            fire.position, fire.view = body.position, body.view  # 가까이서 잰 위치가 가장 정확 → 덮어씀 (평균 X)
        ready = fire.status == FireStatus.DETECTED and fire.seen_count >= DISPATCH_MIN_SEEN  # 19단계: 출동 기준(본 횟수)을 넘음 (출동하면 ASSIGNED 가 되어 한 번만)
    sync_markers()  # 지도에 표시
    if ready:  # 18단계: 출동 중인 로봇이 있으면 새 지점도 바로 맡김 (반시계 순서 안에 끼어듦), 19단계: 한 번만 보인 건 기다림
        for rid, robot in ROBOTS.items():  # 로봇마다
            if robot.role == RobotRole.FIREFIGHTER and bridge_or_404(rid).busy():  # 출동 중 (남은 포인트가 있음)
                assign_incident(rid, fire)  # 포인트로 추가
    return fire, created  # 지점, 새로 만들었는지


@app.post("/fires", response_model=FirePoint, status_code=status.HTTP_201_CREATED)  # POST /fires, 새로 만들면 201
def report_fire(body: FireCreate, response: Response):  # body: 요청 본문 검증, response: 응답 코드를 바꿀 때 사용
    """발견 지점 보고 (화재 · 요구조자). 0.5 m 안에 같은 종류의 진행 중인 지점이 있으면 새로 만들지 않고 갱신 (200)"""  # docstring → Swagger 설명
    if body.robot_id not in ROBOTS:  # 등록되지 않은 로봇이 보고하면
        raise HTTPException(status_code=404, detail=f"로봇 '{body.robot_id}'을(를) 찾을 수 없습니다.")  # 404 로 거부
    fire, created = register_incident(body)  # 등록 · 합치기
    if not created:  # 새로 만든 게 아니면
        response.status_code = status.HTTP_200_OK  # 201 대신 200
    return fire  # 지점


@app.get("/fires", response_model=list[FirePoint])  # GET /fires, 응답은 화재 지점 리스트
def list_fires(fire_status: FireStatus | None = None):  # 쿼리 파라미터 (이름을 status 로 하면 위의 status 모듈과 겹쳐서 fire_status)
    """화재 지점 목록 (?fire_status=detected 처럼 거르기 가능)"""  # docstring → Swagger 설명
    if fire_status is None:  # 거르기 조건이 없으면
        return FIRES  # 전체 반환
    return [f for f in FIRES if f.status == fire_status]  # 그 상태인 것만 반환


@app.get("/fires/{fire_id}", response_model=FirePoint)  # GET /fires/1 처럼 번호로 조회
def get_fire(fire_id: int):  # int 라서 /fires/abc 는 자동으로 422
    """화재 지점 하나 조회"""  # docstring → Swagger 설명
    for fire in FIRES:  # 하나씩 확인
        if fire.id == fire_id:  # 번호가 같으면
            return fire  # 찾은 화재 지점 반환
    raise HTTPException(status_code=404, detail=f"화재 지점 {fire_id}을(를) 찾을 수 없습니다.")  # 끝까지 못 찾으면 404


@app.get("/camera/status")  # GET /camera/status: 카메라 프레임이 들어오는지 확인용
def camera_status():  # 6-1단계 확인용 엔드포인트
    """카메라 프레임 수신 상태 (확인용)"""  # docstring → Swagger 설명
    bridge = app.state.bridges["pinky1"][0]  # lifespan 에서 만든 pinky1 ROS2 노드 꺼내기
    return {"frames": bridge.frame_count, "has_frame": bridge.get_jpeg() is not None}  # 받은 프레임 수, 최신 프레임 유무


# ----------------------------------------------------------------- 6단계: 카메라
def get_camera_bridge(robot_id: str):  # 사진 API 와 영상 API 가 같이 쓰는 검사 함수 (중복 제거)
    """robot_id 의 카메라 노드를 돌려줌, 없으면 404"""  # 엔드포인트가 아니라 일반 함수 (@app.get 없음)
    if robot_id not in ROBOTS:  # 없는 로봇이면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404 (부른 엔드포인트도 여기서 멈춤)
    return app.state.bridges[robot_id][0]  # 그 로봇 도메인의 ROS 노드(CameraBridge) 를 돌려줌


@app.get(  # 인자가 길어서 여러 줄로 나눠 씀
    "/robots/{robot_id}/camera.jpg",  # GET /robots/pinky1/camera.jpg: 사진 1장
    response_class=Response,  # JSON 변환 없이 응답을 직접 만든다고 알림
    responses={200: {"content": {"image/jpeg": {}}, "description": "최신 카메라 사진 (JPEG)"}},  # Swagger 문서: 성공 시 JPEG → 응답 칸에 사진 표시
)  # 데코레이터 끝
def get_camera_snapshot(robot_id: str):  # 경로의 {robot_id} 를 받음
    """로봇 카메라의 최신 사진 1장"""  # docstring → Swagger 설명
    jpeg = get_camera_bridge(robot_id).get_jpeg()  # 로봇·카메라 검사(실패 시 404) 후 최신 JPEG 꺼내기 (2초보다 오래되면 None)
    if jpeg is None:  # 프레임이 없거나 오래됐으면 (카메라 끊김)
        raise HTTPException(status_code=503, detail="카메라 프레임이 2초 넘게 들어오지 않았습니다.")  # 503: 지금은 제공 불가
    return Response(content=jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})  # JPEG 그대로 응답, 브라우저 캐시 금지


@app.get(  # 인자가 길어서 여러 줄로 나눠 씀
    "/robots/{robot_id}/lidar.jpg",  # GET /robots/pinky1/lidar.jpg: 라이다 스캔 그림
    response_class=Response,  # JSON 변환 없이 응답을 직접 만든다고 알림
    responses={200: {"content": {"image/jpeg": {}}, "description": "라이다 스캔을 위에서 본 그림 (JPEG)"}},  # Swagger 문서
)  # 데코레이터 끝
def get_lidar_image(robot_id: str, max_range: float = 1.1):  # max_range: 그림 가장자리까지 거리 [m] (?max_range=3 처럼 바꿀 수 있음)
    """라이다 스캔 그림 (로봇 = 가운데 흰 삼각형, 위쪽 = 로봇 앞)"""  # docstring → Swagger 설명
    jpeg = get_camera_bridge(robot_id).get_scan_jpeg(max_range=max_range)  # 로봇 검사(지금 ROS 노드는 pinky1 용 1개) 후 그림 만들기
    if jpeg is None:  # 스캔이 없거나 오래됐으면
        raise HTTPException(status_code=503, detail="라이다 스캔이 2초 넘게 들어오지 않았습니다.")  # 503
    return Response(content=jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})  # JPEG 응답, 캐시 금지


async def mjpeg_frames(bridge, fps: float = 10.0):  # 비동기 생성기: 사진을 하나씩 계속 내보냄
    """최신 JPEG 를 fps 간격으로 계속 내보내는 비동기 생성기"""  # StreamingResponse 가 yield 된 조각을 하나씩 브라우저로 보냄
    try:  # 서버 종료·연결 끊김으로 취소될 때를 대비
        while True:  # 브라우저가 연결을 끊을 때까지 무한 반복
            jpeg = bridge.get_jpeg()  # 최신 JPEG (오래됐으면 None)
            if jpeg is not None:  # 신선한 사진이 있으면
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"  # 구분선 + 조각 헤더 + 사진 + 줄바꿈 = MJPEG 한 조각
            await asyncio.sleep(1.0 / fps)  # 0.1초 대기 (await: 기다리는 동안 서버가 다른 요청 처리 가능)
    except asyncio.CancelledError:  # 취소되면
        return  # 조용히 끝냄


@app.get("/robots/{robot_id}/camera", response_class=StreamingResponse)  # GET /robots/pinky1/camera: 실시간 영상
async def get_camera_stream(robot_id: str):  # async def: 비동기 엔드포인트
    """로봇 카메라 실시간 영상 (MJPEG). Swagger 말고 브라우저 주소창에서 열 것"""  # Swagger 는 끝나지 않는 응답을 계속 기다리기만 함
    bridge = get_camera_bridge(robot_id)  # 로봇·카메라 검사 (실패 시 404, 스트림 시작 전에 확인)
    return StreamingResponse(  # 생성기가 내보내는 조각들을 이어서 보내는 응답
        mjpeg_frames(bridge),  # 사진 조각을 만드는 생성기
        media_type="multipart/x-mixed-replace; boundary=frame",  # "frame 구분선마다 화면을 교체해서 보여 줘"
        headers={"Cache-Control": "no-store"},  # 캐시 금지
    )  # StreamingResponse 끝


# ----------------------------------------------------------------- 8단계: 로봇 연결 확인
async def ping(ip: str) -> bool:  # ip 로 ping 을 1번 보내서 응답이 오면 True
    proc = await asyncio.create_subprocess_exec(  # 터미널 명령 ping 을 별도 프로세스로 실행 (기다리는 동안 서버는 다른 요청 처리)
        "ping", "-c", "1", "-W", "1", ip,  # -c 1: 1번만 보냄, -W 1: 응답을 1초까지만 기다림
        stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL,  # 화면 출력은 버림 (성공/실패 결과만 필요)
    )  # 프로세스 시작 끝
    return await proc.wait() == 0  # ping 이 끝날 때까지 기다림, 종료 코드 0 = 응답 받음


@app.get("/robots/{robot_id}/link")  # GET /robots/pinky1/link: 실물 로봇 연결 상태
async def robot_link(robot_id: str):  # async: ping 을 기다리는 동안 서버 전체가 멈추지 않게
    """로봇 연결 상태: 네트워크(ping) + ROS2 토픽 발행자 수"""  # docstring → Swagger 설명
    if robot_id not in ROBOTS:  # 없는 로봇이면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404
    ip = ROBOT_IPS[robot_id]  # 이 로봇의 IP (모르면 None)
    network = await ping(ip) if ip else None  # IP 를 알면 ping, 모르면 None (확인 안 함)
    bridge = app.state.bridges[robot_id][0]  # 그 로봇 도메인의 ROS 노드
    topics = bridge.publisher_counts(ROS_TOPICS)  # {토픽: 발행자 수}
    camera_url = ROBOT_SETUP.get(robot_id, {}).get("camera_url")  # 핑키 카메라 스트리머 주소 (블루투스로 카메라를 켤 때 저장됨)
    camera = None  # 주소를 모르면 None (확인 안 함)
    if camera_url:  # 주소를 알면
        snapshot = await asyncio.to_thread(fetch_bytes, camera_url + "/snapshot")  # 사진 1장 받아 보기 (기다리는 동안 서버 안 멈춤, 실패하면 None)
        camera = snapshot is not None  # 받았으면 True, 못 받았으면 False (카메라 서비스 꺼짐 · 재부팅 등)
    return {  # JSON 응답
        "robot_id": robot_id,  # 로봇 이름
        "ip": ip,  # 설정된 IP
        "domain_id": bridge.domain_id,  # 서버가 이 로봇을 보는 ROS 도메인 번호
        "network": network,  # True / False / None
        "topics": topics,  # {토픽: 개수} 또는 None
        "camera": camera,  # 카메라 HTTP 응답: True / False / None
        "camera_url": camera_url,  # 확인한 카메라 주소 (대시보드 표시용)
    }  # 응답 끝


# ----------------------------------------------------------------- 9단계: 블루투스 로봇 설정 (Pinky Studio 기능)
SETUP_FILE = Path(__file__).resolve().parent.parent / "data" / "robot_setup.json"  # 설정 저장 파일 (서버를 재시작해도 유지, git 에는 안 올림)
ROBOT_SETUP: dict[str, dict] = {"pinky1": {}, "pinky2": {}}  # 로봇 id → 마지막으로 읽은 설정 (블루투스 주소, Wi-Fi, IP, 도메인)
if SETUP_FILE.exists():  # 저장해 둔 설정이 있으면
    ROBOT_SETUP.update(json.loads(SETUP_FILE.read_text()))  # 불러와서 덮어씀
SIM = os.environ.get("PINKY_SIM") == "1"  # 시뮬레이션 모드 (sim/start_sim.sh 의 MuJoCo 로봇, ./start_all.sh --sim 이 켬)
if SIM:  # 시뮬레이션이면 실물 설정(IP · 실물 카메라) 대신 이 PC 를 봄
    SIM_DOMAINS = {"pinky1": 3, "pinky2": 0}  # 실물과 같은 도메인 (sim/start_sim.sh 와 맞춤)
    ROBOT_SETUP = {rid: {"domain_id": d, "sim": True} for rid, d in SIM_DOMAINS.items()}  # 메모리에서만 바꿈 (파일은 그대로)
    ROBOT_IPS.update({rid: "127.0.0.1" for rid in SIM_DOMAINS})  # 로봇 = 이 PC
for _rid, _info in ROBOT_SETUP.items():  # 로봇마다
    if not ROBOT_IPS.get(_rid) and _info.get("ip"):  # 환경변수 IP 가 없고 저장된 IP 가 있으면
        ROBOT_IPS[_rid] = _info["ip"]  # 연결 확인(ping) 에 저장된 IP 사용


def robot_domain(robot_id: str) -> int:  # 이 로봇을 볼 ROS 도메인: 환경변수 → 블루투스로 읽은 값 → ROS_DOMAIN_ID → 0
    env = os.environ.get(f"{robot_id.upper()}_DOMAIN")  # 예: PINKY1_DOMAIN=3
    if env is not None:  # 환경변수가 있으면
        return int(env)  # 그 값
    saved = ROBOT_SETUP.get(robot_id, {}).get("domain_id")  # 로봇 관제 탭에서 읽은 핑키 도메인
    if saved is not None:  # 있으면
        return int(saved)  # 그 값 (pinky1 = 3, pinky2 = 0)
    return int(os.environ.get("ROS_DOMAIN_ID", "0"))  # 없으면 서버 기본 도메인


def setup_dds():  # 학원 Wi-Fi 는 멀티캐스트(자동 탐색)를 막아서, 도메인마다 그 로봇 IP 로 직접 찾아가게 설정
    if "CYCLONEDDS_URI" in os.environ:  # 직접 설정한 값이 있으면
        return  # 건드리지 않음
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")  # 통신 방식: CycloneDDS (도메인마다 다른 피어를 줄 수 있음, pinky1 과 같은 방식)
    os.environ.pop("ROS_STATIC_PEERS", None)  # 예전 방식(모든 도메인에 같은 피어 → 두 로봇 데이터가 섞임) 은 끔
    peers: dict[int, list[str]] = {}  # 도메인 → 그 도메인 로봇 IP 목록
    for rid in ROBOTS:  # 로봇마다
        if ROBOT_IPS.get(rid):  # IP 를 알면
            peers.setdefault(robot_domain(rid), []).append(ROBOT_IPS[rid])  # 그 로봇 도메인에 IP 추가
    domains = "".join(  # 도메인마다 설정 한 덩어리
        f'<Domain id="{d}"><Discovery><Peers><Peer address="127.0.0.1"/>'  # 같은 PC 의 ROS 도구도 보이게
        + "".join(f'<Peer address="{ip}"/>' for ip in ips)  # 이 도메인 로봇 IP 만 (다른 로봇과 안 섞임)
        + "</Peers><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex></Discovery></Domain>"  # 로봇 안 프로그램이 많아도(포트 50개까지) 다 찾음
        for d, ips in peers.items()  # 도메인, IP 목록
    )  # 문자열 합치기 끝
    os.environ["CYCLONEDDS_URI"] = f"<CycloneDDS>{domains}</CycloneDDS>"  # CycloneDDS 설정 (XML 문자열)


async def nav2_up(ip: str, bridge) -> bool:  # Nav2 가 목표를 받을 수 있는지: 액션 서버가 보이고 + 핑키에서 프로세스도 도는지
    if not bridge.nav_ready():  # 액션 서버가 안 보이면
        return False  # 안 됨
    if SIM:  # 시뮬레이션: 핑키 Jupyter 가 없어서 프로세스는 확인 못 함 (Nav2 는 이 PC 에서 직접 켬)
        return True  # 액션 서버만 보이면 됨
    return await shell_or_503(robot_shell.nav2_running(ip))  # 끈 직후엔 ROS 가 액션 서버를 잠시 더 기억해서 프로세스도 확인


CALIB_FILE = Path(__file__).resolve().parent / "robot_files" / "robot_calib.json"  # 로봇마다 보정값 (바퀴 간격 · EKF 에서 IMU 쓸지), git 에 올림
CALIB: dict = json.loads(CALIB_FILE.read_text()) if CALIB_FILE.exists() else {}  # 로봇 id → {"wheel_separation", "ekf_imu"}


def calib(robot_id: str, key: str, default=None):  # 로봇 보정값 하나 (없으면 default) — 매번 파일에서 읽음 (고치면 서버를 다시 안 켜도 다음 bringup 부터 적용)
    try:  # 파일이 깨졌으면 예전 값
        CALIB.update(json.loads(CALIB_FILE.read_text()))  # 다시 읽기
    except (OSError, ValueError):  # 실패
        pass  # 그대로
    return CALIB.get(robot_id, {}).get(key, default)  # 값


HOME_FILE = SETUP_FILE.parent / ("homes_sim.json" if SIM else "homes.json")  # 19단계: 로봇마다 홈(출발 위치) 저장 파일 (서버를 다시 켜도 유지, 시뮬은 따로)
HOMES: dict[str, dict] = json.loads(HOME_FILE.read_text()) if HOME_FILE.exists() else {}  # 로봇 id → {"x", "y", "theta"} (지도 좌표)
AUTO_HOME = os.environ.get("AUTO_HOME", "1") == "1"  # 19단계: 할 일을 다 끝내면 홈으로 돌아갈지 (pinky2: 출동 포인트, pinky1: 자율 탐색)


def set_home(robot_id: str, x: float, y: float, theta: float) -> dict:  # 19단계: 홈 정하기 + 파일 저장 + 지도 그림에 표시
    HOMES[robot_id] = {"x": round(x, 3), "y": round(y, 3), "theta": round(theta, 3)}  # 기억
    HOME_FILE.parent.mkdir(parents=True, exist_ok=True)  # 폴더
    HOME_FILE.write_text(json.dumps(HOMES, ensure_ascii=False, indent=2))  # 저장
    if hasattr(app.state, "bridges") and robot_id in app.state.bridges:  # ROS 노드가 있으면
        app.state.bridges[robot_id][0].home = (x, y, theta)  # 지도에 🏠
    return HOMES[robot_id]  # 결과


def go_home(robot_id: str, bridge) -> bool:  # 19단계: 홈으로 Nav2 목표 보내기 → 보냈으면 True (홈 모름 · Nav2 꺼짐 · 수동 조작 중이면 False)
    h = HOMES.get(robot_id)  # 홈
    if h is None or bridge.manual or not bridge.nav_ready():  # 못 가는 상황
        return False  # 안 보냄
    for rid, (other, _) in app.state.bridges.items():  # 21단계: 홈에 다른 로봇이 서 있으면 (홈이 예전 자리로 남아 있는 경우) 안 감
        o = other.get_map_pose() if rid != robot_id else None  # 다른 로봇 위치
        if o is not None and math.dist(o[:2], (h["x"], h["y"])) < 0.25:  # 홈에서 25 cm 안
            print(f"[홈] {robot_id} 홈 ({h['x']}, {h['y']}) 에 {rid} 가 서 있어서 안 가요 → 📌 지금 위치를 홈으로 다시 정하세요")  # 로그
            return False  # 안 보냄
    bridge.nav_send(h["x"], h["y"], h["theta"])  # 홈으로 (도착하면 출발할 때 방향으로 섬)
    print(f"[홈] {robot_id} 홈으로 돌아가요 ({h['x']}, {h['y']})")  # 로그
    lcd(robot_id, "home")  # LCD: 복귀 중
    threading.Thread(target=home_watch, args=(robot_id, bridge, bridge.nav_seq), daemon=True).start()  # 도착할 때까지 지켜보고, Nav2 가 포기하면 다시 보냄
    return True  # 보냄


SAME_DIR = 0.30  # [rad] 이 각도(약 17°) 안이면 "같은 방향" 으로 봄 (다른 로봇 · 이미 등록한 물체를 다시 본 것인지 판단)
OTHER_ROBOT_RANGE = 1.5  # [m] 다른 로봇이 이 거리 안에 있을 때만 "로봇을 본 것" 으로 의심


def angle_gap(a: float, b: float) -> float:  # 두 방향의 차이 [rad] (0 ~ π)
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))  # -π ~ π 로 정리한 뒤 크기


def other_robot_at(robot_id: str, pose: tuple, heading: float) -> str | None:  # 21단계: 지도에서 heading 방향으로 다른 로봇이 보이는 자리에 있으면 그 로봇 id (YOLO 가 핑키의 LED · LCD · 분홍 몸체를 화재 · 요구조자로 잘못 봄)
    for rid, (other, _) in app.state.bridges.items():  # 로봇마다
        o = other.get_map_pose() if rid != robot_id else None  # 다른 로봇의 지도 위 위치 (같은 공유 지도라 좌표가 같음)
        if o is None:  # 나 자신 · 위치 모름
            continue  # 다음
        d = math.dist(pose[:2], o[:2])  # 거리
        if d < OTHER_ROBOT_RANGE and angle_gap(math.atan2(o[1] - pose[1], o[0] - pose[0]), heading) < max(SAME_DIR, math.atan2(0.12, d)):  # 가깝고 그 방향이면 (아주 가까우면 로봇이 화면을 넓게 차지)
            if app.state.bridges[robot_id][0].line_free(pose[0], pose[1], o[0], o[1]):  # 벽에 가려 있지 않으면
                return rid  # 그 로봇을 본 것
    return None  # 아님


def known_incident_at(bridge, pose: tuple, heading: float, kind, dist: float | None = None) -> FirePoint | None:  # 21단계: heading 방향에 이미 등록한 같은 종류가 보이는 자리에 있으면 그 지점 (거리를 잘못 재서 같은 것에 또 다가가는 것 방지)
    with FIRES_LOCK:  # 자물쇠
        for fire in FIRES:  # 등록된 지점마다
            p = fire.position  # 위치
            d = math.dist(pose[:2], (p.x, p.y))  # 거리
            near = abs(dist - d) < 0.4 if dist is not None else d < 1.0  # 22단계: 거리도 맞아야 함 (같은 방향 더 멀리 있는 다른 물체를 "이미 등록한 것" 으로 넘기지 않게). 거리를 못 쟀으면 1 m 안의 것만
            if fire.kind == kind and near and angle_gap(math.atan2(p.y - pose[1], p.x - pose[0]), heading) < max(SAME_DIR, math.atan2(0.12, max(d, 0.01))):  # 같은 종류가 그 방향 · 그 거리에
                if bridge.line_free(pose[0], pose[1], p.x, p.y):  # 벽에 가려 있지 않으면
                    return fire  # 그 지점
    return None  # 없음


def heading_home(robot_id: str, bridge) -> bool:  # 20단계: 마지막으로 보낸 Nav2 목표가 홈인지 (가는 중이거나 도착해서 서 있음)
    h, st = HOMES.get(robot_id), bridge.nav_status()  # 홈, Nav2 상태
    if h is None or st["goal"] is None:  # 홈이 없거나 목표를 보낸 적 없음
        return False  # 아님 (21단계: 상태는 안 봄 — Nav2 가 홈 목표를 포기하고 다시 보내기를 기다리는 3초 사이에 본 것이 등록됐었음)
    return math.dist(st["goal"][:2], (h["x"], h["y"])) < 0.01  # 목표 좌표가 홈과 같으면


BATTERY_MIN = float(os.environ.get("BATTERY_MIN", "25"))  # 20단계: 배터리가 이보다 낮으면 [%] 새 일(탐색 · 순찰 · 출동 · 임무)을 시작하지 않음 (가다가 꺼지면 경기장 안에 멈춤, 0 = 확인 안 함)


def battery_or_409(robot_id: str, bridge):  # 20단계: 배터리가 모자라면 409 (값을 모르면 통과)
    battery = bridge.get_live()["battery"]  # 최신 배터리 [%] (15초 안에 받은 값, 없으면 None)
    if battery is not None and battery < BATTERY_MIN:  # 모자라면
        raise HTTPException(status_code=409, detail=f"🔋 {robot_id} 배터리가 {battery:.0f}% 예요 ({BATTERY_MIN:.0f}% 미만). 충전한 뒤 시작하세요.")  # 409


HOME_TRIES = 3  # 홈으로 가다가 Nav2 가 포기(aborted) 하면 다시 보내는 횟수 (탐색 · 순찰 직후엔 벽 가까이 서 있어서 첫 경로 계획이 자주 실패함)


def home_watch(robot_id: str, bridge, seq: int):  # 홈 가는 목표 지켜보기 (스레드): 포기하면 3초 뒤 다시, 다른 목표가 생기면 그만
    for n in range(HOME_TRIES):  # 다시 보내는 횟수만큼
        while bridge.nav_seq == seq and bridge.nav_state in ("sending", "active"):  # 이 목표로 가는 동안
            time.sleep(0.5)  # 0.5초마다 확인
        if bridge.nav_seq != seq or bridge.nav_state != "aborted":  # 도착했거나, 취소 · 다른 목표로 바뀜
            if bridge.nav_seq == seq:  # 다른 목표로 바뀐 게 아니면 (도착 · 취소)
                lcd(robot_id, "happy 6 idle" if bridge.nav_state == "succeeded" else "idle")  # LCD: 도착하면 웃는 표정 6초 → 기본 표정
            return  # 끝
        time.sleep(3.0)  # costmap 이 정리될 시간
        h = HOMES.get(robot_id)  # 홈 (그 사이 바뀌었을 수 있음)
        busy = EXPLORE.get(robot_id, {}).get("running") or PATROL.get(robot_id, {}).get("running") or bridge.busy()  # 그 사이 다른 일을 시작했는지
        if h is None or bridge.manual or busy or bridge.nav_seq != seq or not bridge.nav_ready():  # 다시 보내면 안 되는 상황
            return  # 끝
        bridge.nav_send(h["x"], h["y"], h["theta"])  # 다시 보내기
        seq = bridge.nav_seq  # 새 목표 번호
        print(f"[홈] {robot_id} 홈으로 다시 보내요 ({n + 1}/{HOME_TRIES})")  # 로그


def save_setup():  # 설정을 파일에 저장
    if SIM:  # 시뮬레이션 중에는 실물 설정 파일을 덮어쓰지 않음
        return  # 저장 안 함
    SETUP_FILE.parent.mkdir(exist_ok=True)  # data 폴더가 없으면 만듦
    SETUP_FILE.write_text(json.dumps(ROBOT_SETUP, ensure_ascii=False, indent=2))  # 사람이 읽기 좋은 JSON 으로 저장


@app.get("/setup/devices")  # GET /setup/devices: 주변 핑키 블루투스 검색 (약 5초)
async def setup_devices():  # async: 검색하는 5초 동안 서버가 멈추지 않게
    """주변 핑키 검색 (블루투스). Pinky Studio 는 꺼 두세요."""  # docstring → Swagger 설명
    try:  # 블루투스 에러 처리
        return await scan_devices()  # [{name, address, rssi}]
    except BleError as e:  # 블루투스가 꺼져 있거나 bleak 이 없으면
        raise HTTPException(status_code=503, detail=str(e))  # 503: 지금은 사용할 수 없음


@app.get("/robots/{robot_id}/setup")  # GET /robots/pinky1/setup: 마지막으로 읽은 설정
def get_setup(robot_id: str):  # 대시보드가 새로고침해도 결과를 다시 보여 주려고
    """마지막으로 읽은 로봇 설정 (블루투스로 다시 묻지 않음)"""  # docstring → Swagger 설명
    if robot_id not in ROBOT_SETUP:  # 없는 로봇이면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404
    return ROBOT_SETUP[robot_id]  # 저장된 설정 (아직 없으면 {})


async def run_setup(robot_id: str, address: str, cmd: dict) -> dict:  # 설정 API 공통: 명령 보내고 결과 저장
    if robot_id not in ROBOT_SETUP:  # 없는 로봇이면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404
    try:  # 블루투스 에러 처리
        evt = await send_command(address, cmd)  # 핑키에 명령 → 최종 응답
    except BleError as e:  # 연결 실패·시간 초과
        raise HTTPException(status_code=503, detail=str(e))  # 503
    if evt.get("event") == "error":  # 핑키가 에러로 답하면
        raise HTTPException(status_code=502, detail=evt.get("message", "핑키가 에러를 보냈습니다."))  # 502: 상대 쪽 에러
    info = ROBOT_SETUP[robot_id]  # 이 로봇의 저장 칸
    info["address"] = address  # 블루투스 주소 기억 (다음 설정 때 사용)
    for key in ("ssid", "ip", "domain_id"):  # 응답에 들어 있을 수 있는 값들
        if evt.get(key) not in (None, "-"):  # 값이 있으면 ("-" 는 핑키가 "없음" 으로 보내는 값)
            info[key] = evt[key]  # 저장
    if evt.get("event") in ("camera_result", "camera_status"):  # 카메라 응답이면
        info["camera_on"] = bool(evt.get("enabled"))  # 켜져 있는지 기억 (대시보드 영상 표시에 사용)
        if str(evt.get("url", "")).startswith("http"):  # 핑키가 영상 주소를 알려 주면 (예: http://192.168.204.63:5000)
            info["camera_url"] = evt["url"]  # 기억
    if info.get("ip"):  # IP 를 알게 됐으면
        ROBOT_IPS[robot_id] = info["ip"]  # 8단계 연결 확인(ping) 에 바로 사용 (서버 재시작 필요 없음)
    save_setup()  # 파일에 저장 (서버를 재시작해도 유지)
    return evt  # 핑키의 응답 그대로 반환


@app.post("/robots/{robot_id}/setup/status")  # POST /robots/pinky1/setup/status: 현재 Wi-Fi·IP·도메인 읽기
async def setup_status(robot_id: str, body: SetupTarget):  # body: 블루투스 주소
    """핑키 현재 상태 (Wi-Fi, IP, 도메인)"""  # docstring → Swagger 설명
    return await run_setup(robot_id, body.address, {"cmd": "status"})  # status 명령


@app.post("/robots/{robot_id}/setup/wifi-scan")  # POST /robots/pinky1/setup/wifi-scan: 핑키 주변 Wi-Fi 목록
async def setup_wifi_scan(robot_id: str, body: SetupTarget):  # body: 블루투스 주소
    """핑키가 보이는 Wi-Fi 목록 (최대 35초)"""  # docstring → Swagger 설명
    return await run_setup(robot_id, body.address, {"cmd": "scan"})  # scan 명령


@app.post("/robots/{robot_id}/setup/wifi")  # POST /robots/pinky1/setup/wifi: 핑키를 Wi-Fi 에 연결
async def setup_wifi(robot_id: str, body: SetupWifi):  # body: 주소 + Wi-Fi 이름 + 비밀번호
    """핑키 Wi-Fi 연결 (최대 60초). 성공하면 IP 가 연결 확인에 바로 반영됨"""  # docstring → Swagger 설명
    cmd = {"cmd": "connect", "ssid": body.ssid}  # connect 명령
    if body.psk:  # 비밀번호가 있으면
        cmd["psk"] = body.psk  # 추가 (오픈망이면 안 보냄)
    return await run_setup(robot_id, body.address, cmd)  # 결과에 ip 가 들어 있음


@app.post("/robots/{robot_id}/setup/domain")  # POST /robots/pinky1/setup/domain: ROS_DOMAIN_ID 설정
async def setup_domain(robot_id: str, body: SetupDomain):  # body: 주소 + 도메인 번호
    """핑키 ROS_DOMAIN_ID 설정 (핑키에서 새 터미널부터 적용)"""  # docstring → Swagger 설명
    return await run_setup(robot_id, body.address, {"cmd": "set_domain", "domain_id": body.domain_id})  # set_domain 명령


@app.post("/robots/{robot_id}/setup/camera")  # POST /robots/pinky2/setup/camera: 핑키 카메라 스트리머 켜기/끄기
async def setup_camera(robot_id: str, body: SetupCamera):  # body: 주소 + 켜기/끄기 + 해상도·fps
    """핑키 카메라 스트리머(Flask, 포트 5000) 켜기/끄기. 켜는 동안 ROS 카메라 노드와 카메라를 같이 못 씀"""  # docstring → Swagger 설명
    cmd = {"cmd": "set_camera", "enabled": body.enabled, "width": body.width, "height": body.height, "fps": body.fps}  # set_camera 명령
    return await run_setup(robot_id, body.address, cmd)  # 결과에 url 이 들어 있음


# ----------------------------------------------------------------- 10단계: bringup 시작 / 정지 (핑키 Jupyter 터미널)
def robot_ip_or_409(robot_id: str) -> str:  # bringup API 공통: 로봇 IP 꺼내기
    if robot_id not in ROBOTS:  # 없는 로봇이면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404
    ip = ROBOT_IPS.get(robot_id)  # 저장된 IP
    if not ip:  # 모르면
        raise HTTPException(status_code=409, detail="로봇 IP 를 모릅니다. 로봇 관제 탭에서 상태 읽기를 먼저 해 주세요.")  # 409: 지금 상태로는 못 함
    return ip  # IP


async def shell_or_503(coro):  # 핑키 터미널 작업 실행, 실패하면 503
    try:  # 에러 처리
        return await coro  # 실행
    except robot_shell.ShellError as e:  # 핑키가 꺼졌거나 Jupyter 가 안 열리면
        raise HTTPException(status_code=503, detail=str(e))  # 503


@app.get("/robots/{robot_id}/bringup")  # GET /robots/pinky1/bringup: bringup 이 돌고 있는지
async def bringup_status(robot_id: str):  # async: 핑키 응답을 기다리는 동안 서버가 안 멈춤
    """핑키에서 bringup(바퀴 · 라이다 · 배터리) 이 실행 중인지"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.bringup_running(ip))}  # {"running": true/false}


@app.post("/robots/{robot_id}/bringup/start")  # POST /robots/pinky1/bringup/start: bringup 켜기
async def bringup_start(robot_id: str):  # 이미 켜져 있으면 다시 켜지 않음
    """bringup 시작 (켜지면 바퀴 모터도 켜짐, 로봇을 안전한 곳에 두세요)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    if not await shell_or_503(robot_shell.bringup_running(ip)):  # 꺼져 있을 때만 (두 번 켜면 노드가 겹침)
        await shell_or_503(robot_shell.bringup_start(ip, calib(robot_id, "wheel_separation"), calib(robot_id, "ekf_imu", True), calib(robot_id, "imu_yaw_scale", 1.0)))  # 켜기 (로봇별 바퀴 간격, IMU 는 쓰는 로봇만)
    await asyncio.sleep(2)  # 프로세스가 뜰 시간
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.bringup_running(ip))}  # 켜졌는지 다시 확인해서 반환


@app.post("/robots/{robot_id}/bringup/stop")  # POST /robots/pinky1/bringup/stop: bringup 끄기
async def bringup_stop(robot_id: str):  # 꺼져 있어도 에러 아님
    """bringup 정지 (라이다 · 바퀴 · 배터리 노드 종료)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    await shell_or_503(robot_shell.bringup_stop(ip))  # 끄기
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.bringup_running(ip))}  # 꺼졌는지 확인해서 반환


# ----------------------------------------------------------------- 11단계: 수동 조작 (/cmd_vel)
def bridge_or_404(robot_id: str):  # 수동 조작 API 공통: 그 로봇의 ROS 노드
    if robot_id not in ROBOTS:  # 없는 로봇이면
        raise HTTPException(status_code=404, detail=f"로봇 '{robot_id}'을(를) 찾을 수 없습니다.")  # 404
    return app.state.bridges[robot_id][0]  # 로봇 도메인의 노드


@app.get("/robots/{robot_id}/manual")  # GET /robots/pinky1/manual: 수동 조작 상태
def get_manual(robot_id: str):  # On / Off
    """수동 조작 On/Off 상태"""  # docstring → Swagger 설명
    return {"robot_id": robot_id, "enabled": bridge_or_404(robot_id).manual}  # {"enabled": true/false}


@app.post("/robots/{robot_id}/manual")  # POST /robots/pinky1/manual: 수동 조작 켜기/끄기
def set_manual(robot_id: str, body: ManualMode):  # body: {"enabled": true}
    """수동 조작 On/Off (Off 하면 즉시 정지)"""  # docstring → Swagger 설명
    bridge_or_404(robot_id).set_manual(body.enabled)  # 켜기/끄기
    return {"robot_id": robot_id, "enabled": body.enabled}  # 바뀐 상태


@app.post("/robots/{robot_id}/cmd_vel")  # POST /robots/pinky1/cmd_vel: 속도 명령 (0.5초 유효)
def post_cmd_vel(robot_id: str, body: CmdVel):  # body: {"linear": 0.1, "angular": 0.0}
    """속도 명령. 0.5초 안에 다시 보내지 않으면 자동 정지 (대시보드는 0.15초마다 보냄)"""  # docstring → Swagger 설명
    try:  # 수동 조작 Off 면 거부
        linear, angular = bridge_or_404(robot_id).drive(body.linear, body.angular)  # 제한 적용 후 저장
    except RuntimeError as e:  # Off
        raise HTTPException(status_code=409, detail=str(e))  # 409: 지금 상태로는 못 함
    return {"robot_id": robot_id, "linear": linear, "angular": angular}  # 실제로 보낸 값 (제한 적용)


@app.post("/robots/{robot_id}/stop")  # POST /robots/pinky1/stop: 즉시 정지
def post_stop(robot_id: str):  # 수동 조작 On/Off 상관없이 언제나 가능
    """즉시 정지 (속도 0)"""  # docstring → Swagger 설명
    bridge_or_404(robot_id).stop()  # 정지
    return {"robot_id": robot_id, "stopped": True}  # 결과


# ----------------------------------------------------------------- 12단계: 부저
@app.post("/robots/{robot_id}/buzzer/canon")  # POST /robots/pinky1/buzzer/canon: 캐논 연주 (약 30초)
async def buzzer_canon(robot_id: str):  # 연주를 시작만 하고 바로 응답
    """핑키 부저로 파헬벨 캐논 연주 (app/robot_scripts/canon.py)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    await shell_or_503(robot_shell.play_script(ip, "canon"))  # 핑키에 스크립트 보내서 실행
    return {"robot_id": robot_id, "playing": "canon"}  # 결과


@app.post("/robots/{robot_id}/buzzer/siren")  # POST /robots/pinky1/buzzer/siren: 사이렌 (약 10초)
async def buzzer_siren(robot_id: str):  # 시작만 하고 바로 응답
    """소방차 사이렌: 부저 음이 오르내리고 LED 가 빨강/파랑으로 깜빡임 (app/robot_scripts/siren.py)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    await shell_or_503(robot_shell.play_script(ip, "siren"))  # 핑키에 스크립트 보내서 실행
    return {"robot_id": robot_id, "playing": "siren"}  # 결과


@app.post("/robots/{robot_id}/buzzer/stop")  # POST /robots/pinky1/buzzer/stop: 연주 · 사이렌 멈춤
async def buzzer_stop(robot_id: str):  # 연주 중이 아니어도 에러 아님
    """부저 연주 · 사이렌 멈춤 (LED 도 끔)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    await shell_or_503(robot_shell.stop_scripts(ip))  # 멈춤
    return {"robot_id": robot_id, "playing": None}  # 결과


# ----------------------------------------------------------------- 13단계: 스크린샷 (카메라 + 라이다 + 상태를 한 장으로 저장)
SCREENSHOT_DIR = SETUP_FILE.parent / "screenshots"  # 저장 폴더: 프로젝트/data/screenshots (git 에는 안 올림)


def fetch_bytes(url: str) -> bytes | None:  # URL 에서 파일 받기 (실패하면 None)
    import urllib.request  # 표준 라이브러리 HTTP (이 함수에서만 사용)
    try:  # 핑키 카메라가 꺼져 있을 수 있으니
        return urllib.request.urlopen(url, timeout=3).read()  # 3초 안에 받기
    except Exception:  # 연결 실패 등
        return None  # 없음


def make_screenshot(robot_id: str, camera: bytes) -> "np.ndarray":  # 카메라 사진 + 아래 글자줄 (로봇 · 시각 · 위치 · 배터리)
    import cv2  # OpenCV: 그림 읽기 · 합치기 · 글자
    import numpy as np  # 그림 배열
    img = cv2.imdecode(np.frombuffer(camera, np.uint8), cv2.IMREAD_COLOR)  # JPEG bytes → 그림 (원래 크기 그대로)
    live = app.state.bridges[robot_id][0].get_live()  # 위치 · 배터리
    pose, battery = live["pose"], live["battery"]  # 꺼내기
    info = f"{robot_id}  {datetime.now():%Y-%m-%d %H:%M:%S}"  # 로봇 이름 + 시각 (cv2 글자는 영어만)
    info += f"  x {pose[0]:.2f} y {pose[1]:.2f} th {pose[2]:.2f}" if pose else "  pose -"  # 위치
    info += f"  battery {battery:.0f}%" if battery is not None else "  battery -"  # 배터리
    bar = np.full((36, img.shape[1], 3), (36, 29, 43), np.uint8)  # 아래 글자줄 배경 (사진과 같은 폭)
    cv2.putText(bar, info, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 105, 255), 1, cv2.LINE_AA)  # 핫핑크 글자
    return cv2.vconcat([img, bar])  # 위: 카메라, 아래: 글자줄


@app.post("/robots/{robot_id}/screenshot")  # POST /robots/pinky1/screenshot: 지금 카메라 화면 저장
async def take_screenshot(robot_id: str, camera_only: bool = False):  # camera_only=true 면 글자줄 없이 카메라 사진만 (수동 조작 Space 키, YOLO 학습용)
    """스크린샷 저장 (카메라 + 위치 · 배터리 글자, camera_only=true 면 카메라만) → data/screenshots/"""  # docstring → Swagger 설명
    import cv2  # JPEG 저장
    bridge = bridge_or_404(robot_id)  # 로봇 노드 (없는 로봇이면 404)
    setup = ROBOT_SETUP.get(robot_id, {})  # 블루투스로 읽은 설정 (실물 카메라 주소)
    camera = None  # 카메라 사진
    if setup.get("camera_on") and setup.get("camera_url"):  # 실물 카메라 스트리머가 켜져 있으면
        camera = await asyncio.to_thread(fetch_bytes, setup["camera_url"] + "/snapshot")  # 핑키에서 사진 1장 (기다리는 동안 서버 안 멈춤)
    if camera is None:  # 실물 카메라가 없으면
        camera = bridge.get_jpeg()  # ROS 카메라 (시뮬 등)
    if camera is None:  # 그래도 없으면
        raise HTTPException(status_code=503, detail="카메라 신호가 없어서 찍을 수 없습니다.")  # 503
    SCREENSHOT_DIR.mkdir(parents=True, exist_ok=True)  # 폴더 없으면 만들기
    stem = f"{robot_id}_{datetime.now():%Y%m%d_%H%M%S}"  # 파일 이름: pinky1_20261121_141530
    path, n = SCREENSHOT_DIR / f"{stem}.jpg", 1  # 저장할 곳, 겹칠 때 붙일 번호
    while path.exists():  # 1초 안에 여러 번 찍어서 이름이 겹치면 (Space 연타)
        path, n = SCREENSHOT_DIR / f"{stem}_{n}.jpg", n + 1  # pinky1_20261121_141530_1.jpg 처럼 번호 붙이기 (덮어쓰지 않게)
    if camera_only:  # 카메라만이면
        path.write_bytes(camera)  # 핑키가 준 JPEG 그대로 저장 (다시 압축하지 않아서 화질 그대로)
    else:  # 기본: 글자줄 포함
        img = make_screenshot(robot_id, camera)  # 사진 + 글자줄
        cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 90])  # 저장
    return {"robot_id": robot_id, "path": str(path), "camera_only": camera_only}  # 저장 위치


# ----------------------------------------------------------------- 15단계: SLAM 지도 만들기 (핑키에서 slam_toolbox, 지도는 PC 에 저장)
MAP_DIR = SETUP_FILE.parent / "maps"  # 지도 저장 폴더: 프로젝트/data/maps (pgm + yaml)


@app.get("/robots/{robot_id}/slam")  # GET /robots/pinky1/slam: SLAM 상태 + 지도 정보
async def slam_status(robot_id: str):  # 핑키 터미널로 확인 (약 1초)
    """SLAM 실행 여부, 지금 지도 크기, 지도 위 로봇 위치"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    pose = bridge.get_map_pose()  # 지도 위 위치 (SLAM 이 꺼졌으면 None)
    return {  # 결과
        "robot_id": robot_id,  # 로봇
        "running": await shell_or_503(robot_shell.slam_running(ip)),  # SLAM 실행 중인지
        "map": bridge.map_info(),  # 지도 크기 (없으면 None)
        "pose": [round(v, 3) for v in pose] if pose else None,  # 지도 좌표 (x, y, theta)
    }  # 끝


@app.post("/robots/{robot_id}/slam/start")  # POST /robots/pinky1/slam/start: SLAM 켜기
async def slam_start(robot_id: str, reset_origin: bool = False):  # bringup 이 켜져 있어야 함 (라이다 · odom 필요)
    """SLAM 시작. 지도의 (0, 0) = odom 원점 = bringup 을 켠 자리.
    reset_origin=true 면 bringup 을 다시 켜서 지금 자리를 (0, 0) 으로 만든 뒤 시작 (약 15초)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    if reset_origin and not await shell_or_503(robot_shell.slam_running(ip)):  # 원점을 지금 자리로 (SLAM 이 꺼져 있을 때만)
        await shell_or_503(robot_shell.bringup_stop(ip))  # bringup 끄기
        await shell_or_503(robot_shell.bringup_start(ip, calib(robot_id, "wheel_separation"), calib(robot_id, "ekf_imu", True), calib(robot_id, "imu_yaw_scale", 1.0)))  # 다시 켜기 → odom 이 (0, 0) 부터 다시 셈 (로봇별 바퀴 간격, IMU 는 쓰는 로봇만)
        await asyncio.sleep(5)  # 라이다 · 모터가 준비될 시간
    if not await shell_or_503(robot_shell.bringup_running(ip)):  # bringup 이 꺼져 있으면
        raise HTTPException(status_code=409, detail="bringup 이 꺼져 있어요. 로봇 관제 탭에서 bringup 을 먼저 시작하세요.")  # 409
    if await shell_or_503(robot_shell.localization_running(ip)):  # 17단계: 위치 추정이 켜져 있으면 (둘 다 /map 과 map→odom 을 보내서 싸움)
        raise HTTPException(status_code=409, detail="위치 추정이 켜져 있어요. 위치 추정을 먼저 끄세요.")  # 409
    if not await shell_or_503(robot_shell.slam_running(ip)):  # 꺼져 있을 때만 (두 번 켜면 노드가 겹침)
        bridge_or_404(robot_id).clear_map()  # 이전 지도 지우기
        await shell_or_503(robot_shell.slam_start(ip))  # 켜기
        await asyncio.sleep(2)  # 프로세스가 뜰 시간
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.slam_running(ip))}  # 켜졌는지 확인


@app.post("/robots/{robot_id}/slam/stop")  # POST /robots/pinky1/slam/stop: SLAM 끄기
async def slam_stop(robot_id: str):  # 마지막 지도는 서버에 남아 있어서 끈 뒤에도 저장 가능
    """SLAM 정지 (마지막 지도는 서버에 남음 → 저장 가능)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    await shell_or_503(robot_shell.slam_stop(ip))  # 끄기
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.slam_running(ip))}  # 꺼졌는지 확인


@app.get(  # GET /robots/pinky1/map.jpg: 지금 지도 그림
    "/robots/{robot_id}/map.jpg",  # 주소
    response_class=Response,  # JPEG 를 직접 돌려줌
    responses={200: {"content": {"image/jpeg": {}}}},  # Swagger 에 이미지 응답이라고 표시
)  # 데코레이터 끝
def map_jpg(robot_id: str, size: int = 480):  # size: 그림 한 변 픽셀
    """SLAM 지도 그림 (벽 = 핫핑크, + = 원점, 흰 삼각형 = 로봇)"""  # docstring → Swagger 설명
    jpeg = bridge_or_404(robot_id).get_map_jpeg(size=max(120, min(size, 1000)))  # 그리기 (크기 제한)
    if jpeg is None:  # 지도가 없으면
        raise HTTPException(status_code=503, detail="지도가 아직 없어요. SLAM 을 시작하세요.")  # 503
    return Response(content=jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})  # 캐시 금지 (매번 최신)


@app.post("/robots/{robot_id}/map/save")  # POST /robots/pinky1/map/save: 지도를 PC 에 저장
def map_save(robot_id: str, body: MapSave):  # data/maps/<name>.pgm + .yaml
    """지금 지도를 data/maps/<name>.pgm · .yaml 로 저장 (Nav2 에서 그대로 사용 가능)"""  # docstring → Swagger 설명
    files = bridge_or_404(robot_id).get_map_files(body.name)  # 파일 내용 만들기
    if files is None:  # 지도가 없으면
        raise HTTPException(status_code=409, detail="저장할 지도가 없어요. SLAM 을 먼저 시작하세요.")  # 409
    pgm_path, yaml_path = MAP_DIR / f"{body.name}.pgm", MAP_DIR / f"{body.name}.yaml"  # 저장 위치
    if yaml_path.exists() and not body.overwrite:  # 같은 이름이 있고 덮어쓰기가 아니면
        raise HTTPException(status_code=409, detail=f"'{body.name}' 지도가 이미 있어요. 다른 이름을 쓰거나 덮어쓰기를 켜세요.")  # 409
    MAP_DIR.mkdir(parents=True, exist_ok=True)  # 폴더 없으면 만들기
    pgm_path.write_bytes(files[0])  # 그림
    yaml_path.write_text(files[1])  # 설정
    return {"robot_id": robot_id, "pgm": str(pgm_path), "yaml": str(yaml_path), "map": bridge_or_404(robot_id).map_info()}  # 결과


@app.post("/robots/{robot_id}/map/load")  # POST /robots/pinky1/map/load: 저장된 지도 불러오기
def map_load(robot_id: str, body: MapLoad):  # data/maps/<name>.yaml
    """저장된 지도를 불러와 대시보드 지도 칸에 표시 (SLAM 이 켜져 있으면 다음 /map 이 덮어씀)"""  # docstring → Swagger 설명
    yaml_path = MAP_DIR / f"{body.name}.yaml"  # 설정 파일 위치
    if not yaml_path.exists():  # 없으면
        raise HTTPException(status_code=404, detail=f"'{body.name}' 지도가 없어요. data/maps 를 확인하세요.")  # 404
    try:  # 그림 파일이 빠졌을 수 있으니
        info = bridge_or_404(robot_id).load_map_file(yaml_path)  # 읽어서 교체
    except FileNotFoundError as e:  # 그림이 없음
        raise HTTPException(status_code=404, detail=f"지도 그림 파일이 없어요: {e}")  # 404
    return {"robot_id": robot_id, "name": body.name, "map": info}  # 결과


SHARED_FILE = SETUP_FILE.parent / "shared_map.json"  # 공유 지도 이름 (두 로봇이 위치 추정에 같이 쓰는 지도, 서버를 다시 켜도 유지)
_BG_TASKS: set = set()  # 백그라운드 작업 (지도 다듬기) 이 끝나기 전에 사라지지 않게 잡아 둠


def shared_map_name() -> str | None:  # 지금 공유 지도 이름 (없으면 None)
    try:  # 파일이 없거나 깨졌을 수 있으니
        return json.loads(SHARED_FILE.read_text())["name"]  # 이름
    except (OSError, ValueError, KeyError):  # 없음
        return None  # 모름


async def clean_after_explore(e: dict, name: str):  # 탐색이 끝난 지도를 다듬어서 후보 + 점수 → 탐색 상태(e["clean"]) 에 기록
    e["cleaning"] = True  # 대시보드: 🧹 다듬는 중
    try:  # 실패해도 탐색 결과는 그대로
        e["clean"] = await asyncio.to_thread(map_clean.auto_clean, MAP_DIR, name, shared_map_name())  # 똑바로 → 다듬기 → 점수 (몇 초)
        print(f"[지도] {name} 다듬기 → {e['clean']}")  # 로그
    except Exception as ex:  # 다듬기 실패 (벽이 너무 적거나 사각형이 아님 등)
        e["clean"] = {"error": str(ex)}  # 기록
        print(f"[지도] {name} 다듬기 실패: {ex}")  # 로그
    finally:  # 끝
        e["cleaning"] = False  # 다 됨


@app.get("/maps/shared")  # GET /maps/shared: 지금 공유 지도
def get_shared_map():  # {"name": ... 또는 None}
    """두 로봇이 위치 추정에 같이 쓰는 지도 (대시보드 위치 추정 칸의 기본값)"""  # docstring → Swagger 설명
    return {"name": shared_map_name()}  # 이름


@app.post("/maps/shared")  # POST /maps/shared: 이 지도를 공유 지도로
def set_shared_map(body: MapLoad):  # body: {"name": "explore_..._clean"}
    """공유 지도 정하기 (위치 추정을 다시 켜야 로봇에 적용돼요)"""  # docstring → Swagger 설명
    if not (MAP_DIR / f"{body.name}.yaml").exists():  # 없는 지도
        raise HTTPException(status_code=404, detail=f"'{body.name}' 지도가 없어요.")  # 404
    SHARED_FILE.parent.mkdir(parents=True, exist_ok=True)  # 폴더
    SHARED_FILE.write_text(json.dumps({"name": body.name}, ensure_ascii=False))  # 저장
    return {"name": body.name}  # 결과


@app.get("/maps/{name}/image")  # GET /maps/explore_X/image: 저장된 지도 그림 (PNG)
def map_image(name: str):  # 대시보드에서 원본 · 다듬은 지도를 나란히 보여 줄 때
    """저장된 지도(data/maps/<name>.pgm) 를 PNG 로 (벽 진하게, 모르는 곳 회색)"""  # docstring → Swagger 설명
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,60}", name):  # 경로 문자 막기
        raise HTTPException(status_code=400, detail="지도 이름이 이상해요.")  # 400
    try:  # 파일이 없을 수 있으니
        return Response(content=map_clean.render_png(MAP_DIR / f"{name}.pgm"), media_type="image/png")  # PNG
    except FileNotFoundError:  # 없음
        raise HTTPException(status_code=404, detail=f"'{name}' 지도가 없어요.")  # 404


@app.get("/maps")  # GET /maps: 저장된 지도 목록
def list_maps():  # data/maps 안의 yaml
    """저장된 지도 목록 (data/maps)"""  # docstring → Swagger 설명
    if not MAP_DIR.exists():  # 폴더가 없으면
        return []  # 없음
    return [  # 이름 · 수정 시각
        {"name": p.stem, "yaml": str(p), "modified": datetime.fromtimestamp(p.stat().st_mtime).isoformat(timespec="seconds")}  # 한 개
        for p in sorted(MAP_DIR.glob("*.yaml"))  # yaml 마다
    ]  # 끝


# ----------------------------------------------------------------- 17단계: 위치 추정 (저장된 지도 + AMCL, SLAM 대신)
LOC_MAP_NAME: dict[str, str] = {}  # 로봇 id → 위치 추정에 쓰고 있는 지도 이름 (상태 표시용)


@app.get("/robots/{robot_id}/localization")  # GET /robots/pinky2/localization: 위치 추정 상태
async def localization_status(robot_id: str):  # 핑키 터미널로 확인 (약 1초)
    """위치 추정(map_server + AMCL) 실행 여부와 쓰고 있는 지도"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    running = await shell_or_503(robot_shell.localization_running(ip))  # 켜졌는지
    return {"robot_id": robot_id, "running": running, "map": LOC_MAP_NAME.get(robot_id) if running else None}  # 결과


@app.post("/robots/{robot_id}/localization/start")  # POST /robots/pinky2/localization/start: 저장된 지도로 위치 추정 시작
async def localization_start(robot_id: str, body: MapLoad):  # body: {"name": "pinky_map_edited"}
    """저장된 지도(data/maps/<name>.yaml) 를 핑키에 보내고 map_server + AMCL 실행. SLAM 과 같이 못 씀"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    yaml_path = MAP_DIR / f"{body.name}.yaml"  # 지도 설정 파일
    if not yaml_path.exists():  # 없으면
        raise HTTPException(status_code=404, detail=f"'{body.name}' 지도가 없어요. data/maps 를 확인하세요.")  # 404
    if await shell_or_503(robot_shell.slam_running(ip)):  # SLAM 이 켜져 있으면 (둘 다 /map 과 map→odom 을 보내서 싸움)
        raise HTTPException(status_code=409, detail="SLAM 이 켜져 있어요. SLAM 을 먼저 끄세요.")  # 409
    if await shell_or_503(robot_shell.localization_running(ip)):  # 이미 켜져 있으면 (지도를 바꾸려면 껐다 켜기)
        await shell_or_503(robot_shell.localization_stop(ip))  # 끄기
    try:  # 그림 파일이 빠졌을 수 있으니
        bridge.load_map_file(yaml_path)  # 대시보드 지도 칸에도 같은 지도 표시 (map_server 의 /map 이 오기 전에도 보이게)
        await shell_or_503(robot_shell.localization_start(ip, yaml_path))  # 핑키에 복사 + 실행
    except FileNotFoundError as e:  # 그림 없음
        raise HTTPException(status_code=404, detail=f"지도 그림 파일이 없어요: {e}")  # 404
    LOC_MAP_NAME[robot_id] = body.name  # 기억
    await asyncio.sleep(3)  # launch 가 뜰 시간 (AMCL 은 초기 위치를 받아야 map → odom 을 보냄)
    running = await shell_or_503(robot_shell.localization_running(ip))  # 켜졌는지
    log = "" if running else await shell_or_503(robot_shell.localization_log(ip))  # 안 켜졌으면 로그 끝부분
    return {"robot_id": robot_id, "running": running, "map": body.name, "log": log}  # 결과


@app.get("/robots/{robot_id}/map/xy")  # GET /robots/pinky2/map/xy?u=240&v=300: 지도 그림을 누른 곳 → 지도 좌표
def map_xy(robot_id: str, u: float, v: float, size: int = 480):  # u, v: map.jpg 픽셀 (왼쪽 위 0,0), size: 그림 한 변 (map.jpg 와 같게)
    """지도 그림(map.jpg) 의 픽셀 → 지도 좌표 (x, y) [m]. 대시보드에서 지도를 클릭할 때 사용"""  # docstring → Swagger 설명
    xy = bridge_or_404(robot_id).map_px_to_xy(u, v, size)  # 변환
    if xy is None:  # 지도가 없거나 지도 밖을 눌렀으면
        raise HTTPException(status_code=422, detail="지도 밖이에요. 지도 안을 눌러 주세요.")  # 422
    return {"robot_id": robot_id, "x": round(xy[0], 3), "y": round(xy[1], 3)}  # 결과 [m]


@app.post("/robots/{robot_id}/initial_pose")  # POST /robots/pinky2/initial_pose: 위치 추정(AMCL) 시작 위치 알려 주기
def initial_pose(robot_id: str, body: NavGoal):  # body: {"x": 0.1, "y": -1.4, "theta": 1.57} (목표와 같은 모양: 위치 + 방향)
    """로봇이 지금 지도의 어디에 어느 방향으로 있는지 AMCL 에 알려 줌 (/initialpose)"""  # docstring → Swagger 설명
    bridge_or_404(robot_id).set_initial_pose(body.x, body.y, body.theta)  # 보내기
    set_home(robot_id, body.x, body.y, body.theta)  # 19단계: 시작 위치 = 홈 (모든 일이 끝나면 여기로 돌아옴)
    return {"robot_id": robot_id, "x": body.x, "y": body.y, "theta": body.theta}  # 보낸 값


RELOC_MIN_SCORE = 0.55  # 라이다 스캔이 지도 벽에 이만큼은 얹혀야 믿음 (0 ~ 1, 잘 맞으면 0.7 이상)


@app.post("/robots/{robot_id}/relocalize")  # POST /robots/pinky1/relocalize: 라이다로 지도 위 위치 다시 찾기
async def relocalize(robot_id: str, radius: float = 0.0):  # radius [m]: 지금 추정 위치 근처만 찾기 (0 = 지도 전체)
    """지금 라이다 스캔을 지도와 맞춰 보고 가장 잘 맞는 위치 · 방향을 AMCL 시작 위치로 보냄 (홈은 안 바꿈).
    위치 추정이 틀어졌거나 로봇을 손으로 옮겼을 때 사용. 멈춰 있을 때만."""  # docstring → Swagger 설명
    bridge = bridge_or_404(robot_id)  # ROS 노드
    near = bridge.get_map_pose() if radius > 0 else None  # 근처만 찾을 때의 기준
    found = await asyncio.to_thread(bridge.match_scan, near[:2] if near else None, radius or 0.6)  # 찾기 (1~3초 걸려서 스레드로)
    if found is None:  # 지도 · 라이다가 없음
        raise HTTPException(status_code=409, detail="지도나 라이다 스캔이 없어요. 위치 추정을 먼저 켜세요.")  # 409
    if found["score"] < RELOC_MIN_SCORE:  # 잘 안 맞음 (지도가 실제와 다르거나 로봇이 지도 밖)
        raise HTTPException(status_code=422, detail=f"지도와 잘 안 맞아요 (점수 {found['score']}). 로봇 위치를 📍 로 직접 찍어 주세요.")  # 422
    bridge.set_initial_pose(found["x"], found["y"], found["theta"])  # AMCL 에 알려 줌
    print(f"[위치] {robot_id} 라이다로 다시 잡음 ({found['x']}, {found['y']}, {math.degrees(found['theta']):.0f}°) 점수 {found['score']}")  # 로그
    return {"robot_id": robot_id, **found}  # 결과


@app.get("/robots/{robot_id}/home")  # GET /robots/pinky2/home: 홈(출발 위치)
def get_home(robot_id: str):  # 없으면 home = None
    """홈(출발 위치). 📍 시작 위치를 찍거나 POST /home 으로 정함"""  # docstring → Swagger 설명
    bridge_or_404(robot_id)  # 로봇 확인
    return {"robot_id": robot_id, "home": HOMES.get(robot_id), "auto_home": AUTO_HOME}  # 결과


@app.post("/robots/{robot_id}/home")  # POST /robots/pinky2/home: 지금 위치를 홈으로
def set_home_here(robot_id: str):  # 지도 위 지금 위치 · 방향
    """지금 로봇이 있는 곳(지도 좌표)을 홈으로 정함"""  # docstring → Swagger 설명
    pose = bridge_or_404(robot_id).get_map_pose()  # 지금 위치
    if pose is None:  # 모르면
        raise HTTPException(status_code=409, detail="지도 위 위치를 몰라요. 위치 추정(또는 SLAM)을 먼저 켜세요.")  # 409
    return {"robot_id": robot_id, "home": set_home(robot_id, *pose)}  # 결과


@app.post("/robots/{robot_id}/home/go")  # POST /robots/pinky2/home/go: 홈으로 돌아가기
async def home_go(robot_id: str):  # Nav2 로 이동
    """홈으로 돌아가기 (Nav2). 출동 · 포인트 이동 중이면 먼저 지우거나 끝나야 함"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    if robot_id not in HOMES:  # 홈 모름
        raise HTTPException(status_code=409, detail="홈이 아직 없어요. 📍 시작 위치를 찍거나 '지금 위치를 홈으로' 를 누르세요.")  # 409
    if bridge.manual:  # 수동 조작 중
        raise HTTPException(status_code=409, detail="수동 조작이 켜져 있어요. 끄고 다시 눌러 주세요.")  # 409
    if bridge.busy():  # 남은 포인트가 있으면 (보내도 다음 포인트가 덮어씀)
        raise HTTPException(status_code=409, detail="아직 가야 할 포인트가 있어요. 끝나면 자동으로 홈으로 와요 (바로 오려면 포인트를 지우세요).")  # 409
    if not (await nav2_up(ip, bridge)):  # Nav2 꺼짐
        raise HTTPException(status_code=409, detail="Nav2 가 꺼져 있어요. Nav2 를 먼저 켜세요.")  # 409
    go_home(robot_id, bridge)  # 보내기
    return {"robot_id": robot_id, "home": HOMES[robot_id], **bridge.nav_status()}  # 결과


@app.get("/robots/{robot_id}/points")  # GET /robots/pinky2/points: 찍은 포인트 + Nav2 상태
def get_points(robot_id: str):  # 대시보드가 1초마다 확인
    """찍은 포인트 목록 (status: waiting 대기 · going 이동 중 · done 도착 · failed 실패) + Nav2 진행 상황"""  # docstring → Swagger 설명
    bridge = bridge_or_404(robot_id)  # ROS 노드
    return {"robot_id": robot_id, "points": bridge.get_points(), "nav": bridge.nav_status(), "nav_ready": bridge.nav_ready()}  # 결과


@app.post("/robots/{robot_id}/points")  # POST /robots/pinky2/points: 포인트 찍기 → 차례가 되면 찾아감
async def add_point(robot_id: str, body: NavPoint):  # body: {"x": 0.3, "y": -1.2}
    """포인트 추가. 가까운 곳부터 반시계 순서로 Nav2 로 찾아감 (도착 → 확인 · 음성 → 30초 → 다음)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    if not (await nav2_up(ip, bridge)):  # Nav2 가 준비 안 됐으면
        raise HTTPException(status_code=409, detail="Nav2 가 꺼져 있어요. 위치 추정 칸에서 Nav2 를 먼저 켜세요.")  # 409
    if bridge.manual:  # 수동 조작 중이면 (두 명령이 /cmd_vel 에서 싸움)
        raise HTTPException(status_code=409, detail="수동 조작이 켜져 있어요. 끄고 다시 찍어 주세요.")  # 409
    return {"robot_id": robot_id, "point": bridge.add_point(body.x, body.y)}  # 추가된 포인트 (200: 대시보드 api_post 가 200 만 성공으로 봄)


@app.delete("/robots/{robot_id}/points")  # DELETE /robots/pinky2/points: 모두 지우기
def clear_points(robot_id: str):  # 가는 중이면 멈춤
    """포인트 모두 지우기 + 가는 중이면 목표 취소 · 정지"""  # docstring → Swagger 설명
    bridge_or_404(robot_id).clear_points()  # 비우기 + 취소
    with FIRES_LOCK:  # 18단계: 이 로봇이 맡았다가 못 끝낸 발견 지점은 다시 "발견" 으로 (다시 출동할 수 있게)
        for f in FIRES:  # 지점마다
            if f.assigned_robot == robot_id and f.status in (FireStatus.ASSIGNED, FireStatus.EXTINGUISHING):  # 맡았는데 안 끝난 것
                f.status, f.assigned_robot = FireStatus.DETECTED, None  # 되돌리기
    sync_markers()  # 지도 갱신
    return {"robot_id": robot_id, "points": []}  # 결과


@app.post("/robots/{robot_id}/localization/stop")  # POST /robots/pinky2/localization/stop: 위치 추정 끄기
async def localization_stop(robot_id: str):  # Nav2 가 켜져 있으면 목표부터 취소
    """목표 취소 + 정지 후 위치 추정 종료"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge_or_404(robot_id).nav_cancel()  # 가는 중이면 멈춤 (위치를 모르게 되니까)
    await shell_or_503(robot_shell.localization_stop(ip))  # 끄기
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.localization_running(ip))}  # 꺼졌는지 확인


# ----------------------------------------------------------------- 16단계: 자율 주행 1 (Nav2 켜기 · 목표 보내기 · 취소)
@app.get("/robots/{robot_id}/nav")  # GET /robots/pinky1/nav: Nav2 상태
async def nav_status(robot_id: str):  # 핑키 터미널로 확인 (약 1초)
    """Nav2 실행 여부, 목표를 받을 준비가 됐는지, 지금 목표 · 남은 거리"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    running = await shell_or_503(robot_shell.nav2_running(ip))  # 프로세스가 실제로 도는지
    return {"robot_id": robot_id, "running": running, "ready": running and bridge.nav_ready(), **bridge.nav_status()}  # 결과 (끈 직후엔 ROS 가 액션 서버를 잠시 더 기억하므로 running 과 함께 판단)


@app.post("/robots/{robot_id}/nav/start")  # POST /robots/pinky1/nav/start: Nav2 켜기
async def nav_start(robot_id: str):  # SLAM 또는 위치 추정이 켜져 있어야 함 (지도 · map → odom 필요)
    """Nav2 시작 (bringup + SLAM 또는 위치 추정이 켜져 있어야 함). 준비될 때까지 최대 약 40초 기다림"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    has_map = await shell_or_503(robot_shell.slam_running(ip)) or await shell_or_503(robot_shell.localization_running(ip))  # 17단계: 저장된 지도 + AMCL 로도 가능
    if not has_map:  # 둘 다 꺼져 있으면 (지도 · 위치가 없어서 Nav2 가 못 움직임)
        raise HTTPException(status_code=409, detail="SLAM 이나 위치 추정이 꺼져 있어요. 둘 중 하나를 먼저 시작하세요.")  # 409
    if not await shell_or_503(robot_shell.nav2_running(ip)):  # 꺼져 있을 때만 (두 번 켜면 노드가 겹침)
        await shell_or_503(robot_shell.nav2_start(ip))  # 켜기
    for _ in range(40):  # 최대 40초
        if bridge.nav_ready():  # 목표를 받을 준비가 되면
            break  # 끝
        await asyncio.sleep(1)  # 1초 기다림 (서버는 안 멈춤)
    ready = bridge.nav_ready()  # 최종 확인
    log = "" if ready else await shell_or_503(robot_shell.nav2_log(ip))  # 안 되면 로그 끝부분을 같이 보여 줌
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.nav2_running(ip)), "ready": ready, "log": log}  # 결과


@app.post("/robots/{robot_id}/nav/stop")  # POST /robots/pinky1/nav/stop: Nav2 끄기
async def nav_stop(robot_id: str):  # 목표 취소 → 정지 → Nav2 끄기
    """목표 취소 + 정지 후 Nav2 종료"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge_or_404(robot_id).nav_cancel()  # 먼저 멈춤
    await shell_or_503(robot_shell.nav2_stop(ip))  # 끄기
    return {"robot_id": robot_id, "running": await shell_or_503(robot_shell.nav2_running(ip))}  # 꺼졌는지 확인


@app.post("/robots/{robot_id}/nav/goal")  # POST /robots/pinky1/nav/goal: 지도 위 한 지점으로 가기
async def nav_goal(robot_id: str, body: NavGoal):  # body: {"x": 0.3, "y": 0.0, "theta": 0.0}
    """SLAM 지도 좌표 (x, y) 로 이동 (진행 상황은 GET /nav, 지도 그림에 노란 ×)"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    if not (await nav2_up(ip, bridge)):  # Nav2 가 준비 안 됐으면 (끈 직후엔 ROS 가 액션 서버를 잠시 더 기억해서 프로세스도 확인)
        raise HTTPException(status_code=409, detail="Nav2 가 준비되지 않았어요. POST /nav/start 를 먼저 하세요.")  # 409
    if bridge.manual:  # 수동 조작 중이면 (두 명령이 /cmd_vel 에서 싸움)
        raise HTTPException(status_code=409, detail="수동 조작이 켜져 있어요. 끄고 다시 시도하세요.")  # 409
    bridge.nav_send(body.x, body.y, body.theta)  # 보내기
    return {"robot_id": robot_id, **bridge.nav_status()}  # 지금 상태


@app.post("/robots/{robot_id}/nav/cancel")  # POST /robots/pinky1/nav/cancel: 목표 취소 + 정지
def nav_cancel(robot_id: str):  # Nav2 는 켜 둔 채로
    """지금 목표 취소 + 즉시 정지 (Nav2 는 계속 켜져 있음)"""  # docstring → Swagger 설명
    bridge = bridge_or_404(robot_id)  # ROS 노드
    bridge.nav_cancel()  # 취소 · 정지
    return {"robot_id": robot_id, **bridge.nav_status()}  # 상태


# ----------------------------------------------------------------- 16단계: 자율 탐색 2 · 3 (프론티어 찾기 → 가장 가까운 곳으로 Nav2 → 반복)
@app.get("/robots/{robot_id}/frontiers")  # GET /robots/pinky1/frontiers: 지금 지도의 프론티어 (로봇은 안 움직임)
def frontiers(robot_id: str):  # 지도 그림에 하늘색 점으로도 표시됨
    """지금 지도에서 아직 안 가 본 경계(프론티어) 목록. 각 항목 = 로봇이 서서 바라볼 지점 (x, y) + 경계 칸 수"""  # docstring → Swagger 설명
    bridge = bridge_or_404(robot_id)  # ROS 노드
    fronts = bridge.find_frontiers()  # 찾기
    return {"robot_id": robot_id, "count": len(fronts), "pose": bridge.get_map_pose(), "frontiers": fronts}  # 결과


UNSTICK_US = 0.10  # [m] 초음파가 이보다 가까우면 "벽에 붙음" (벽 앞에서 맴돌 때 뒤로 빼기)
UNSTICK_BACK = 0.08  # [m] 뒤로 뺄 거리
UNSTICK_REAR = 0.20  # [m] 라이다로 본 뒤쪽(±40°) 이 이보다 가까우면 안 뺌 (엉덩이 7.5 cm + 뺄 거리 + 여유, 라이다는 몸 가운데쯤)
UNSTICK_MAX = 3  # 목표 하나에서 최대 이만큼만 (계속 막히면 Nav2 실패 → 다시 시도 로직에 맡김)


async def unstick(bridge) -> bool:  # 벽 앞에서 제자리 맴돌기 + 초음파로 벽이 아주 가까우면 → 목표 취소 · 뒤로 조금 → True (호출한 쪽이 같은 목표를 다시 보냄)
    us = bridge.ultrasonic()  # 앞 초음파 [m] (None = 센서 없음 · 오래됨)
    if us is None or us > UNSTICK_US or not bridge.spinning_in_place():  # 붙지 않았거나 맴돌지 않으면
        return False  # 할 일 없음
    rear = bridge.min_range(math.pi, math.radians(40))  # 뒤쪽 가장 가까운 것 [m]
    if rear is None or rear < UNSTICK_REAR:  # 뒤도 막혔거나 모르면
        return False  # 안 뺌 (Nav2 에 맡김)
    print(f"[빼기] 벽 앞에서 맴돎 (초음파 {us * 100:.0f} cm, 뒤 {rear * 100:.0f} cm) → 뒤로 {UNSTICK_BACK * 100:.0f} cm")  # 로그
    bridge.nav_cancel()  # 지금 목표 취소 + 정지
    speed = 0.04  # [m/s] 천천히
    for _ in range(round(UNSTICK_BACK / speed / 0.2)):  # 0.2초씩 (8 cm ÷ 4 cm/s = 2초)
        bridge.auto_drive(-speed, 0.0)  # 뒤로 (0.5초 유효 → 0.2초마다 갱신)
        await asyncio.sleep(0.2)  # 기다림
    bridge.stop()  # 정지
    await asyncio.sleep(0.5)  # 멈추고 라이다 · costmap 이 새 자리를 볼 시간
    return True  # 뺐음


EXPLORE: dict[str, dict] = {}  # 로봇마다 탐색 상태 {"task": 백그라운드 작업, "running": ..., "phase": ..., ...}
VISITED_RADIUS = 0.15  # [m] 다 본 곳 · 실패한 곳에서 이 거리 안의 프론티어는 같은 곳으로 봄
MAX_FAILS = 2  # 같은 곳에서 이만큼 실패하면 포기 (못 가는 곳을 계속 고르는 무한 반복 방지)
RETRY_DELAY = 5.0  # [s] 실패한 곳은 이 시간이 지난 뒤 다시 시도 (Nav2 costmap 이 커진 SLAM 지도를 따라잡을 시간, 문제해결_1)
GOAL_TIMEOUT = 45.0  # [s] 목표 하나에 이 시간보다 오래 걸리면 포기하고 다음


def explore_info(robot_id: str) -> dict:  # 탐색 상태 (task 는 빼고)
    e = EXPLORE.get(robot_id)  # 상태
    if e is None:  # 한 번도 안 했으면
        return {"robot_id": robot_id, "running": False, "phase": "idle"}  # 기본
    return {"robot_id": robot_id, **{k: v for k, v in e.items() if k != "task"}}  # 작업 객체는 JSON 으로 못 보내서 뺌


async def explore_loop(robot_id: str, ip: str, bridge, e: dict):  # 탐색 본체 (백그라운드에서 돎)
    seen: list[tuple] = []  # 다 본 곳 (도착했거나 가는 길에 이미 다 보임) → 다시 안 감
    fails: list[dict] = []  # 실패한 곳 [{"xy": (x, y), "n": 실패 수, "t": 마지막 실패 시각}] → MAX_FAILS 번까지 다시 시도

    def fail_of(xy):  # xy 근처의 실패 기록 (없으면 None)
        return next((r for r in fails if math.dist(r["xy"], xy) < VISITED_RADIUS), None)  # 가장 먼저 찾은 것

    t0 = time.monotonic()  # 시작 시각
    new_map = False  # 이번에 SLAM 을 새로 켰는지 (= 새 지도 → 예전 홈 좌표는 안 맞음)
    try:  # 끝나면 (정상 · 에러 · 취소) 꼭 멈추기
        e["phase"] = "starting"  # 1) 준비: SLAM · Nav2 켜기
        lcd(robot_id, "search")  # LCD: 탐색 중
        if not await robot_shell.slam_running(ip):  # SLAM 이 꺼져 있으면
            if not await robot_shell.bringup_running(ip):  # bringup 도 꺼져 있으면
                raise RuntimeError("bringup 이 꺼져 있어요. 로봇 관제 탭에서 bringup 을 먼저 시작하세요.")  # 중단
            new_map = True  # 새 지도
            bridge.clear_map()  # 이전 지도 지우기
            await robot_shell.slam_start(ip)  # 켜기
            await asyncio.sleep(4)  # 첫 지도가 나올 시간
        if not await robot_shell.nav2_running(ip):  # Nav2 가 꺼져 있으면
            await robot_shell.nav2_start(ip)  # 켜기
        for _ in range(40):  # 최대 40초
            if bridge.nav_ready():  # 준비되면
                break  # 다음
            await asyncio.sleep(1)  # 기다림
        else:  # 40초 안에 안 되면
            raise RuntimeError("Nav2 가 준비되지 않았어요: " + (await robot_shell.nav2_log(ip, 5))[-300:])  # 중단 (로그 끝 일부)

        if new_map or robot_id not in HOMES:  # 새 지도이거나 홈이 없으면 → 출발 위치를 홈으로 (끝나면 여기로 돌아옴)
            for _ in range(10):  # 지도 위 위치가 나올 때까지 최대 5초 (SLAM 을 막 켰으면 map → odom 이 조금 늦게 옴)
                start = bridge.get_map_pose()  # 지금 위치 = 출발 위치
                if start is not None:  # 알면
                    set_home(robot_id, *start)  # 홈 저장 (data/homes.json + 지도에 🏠)
                    print(f"[홈] {robot_id} 탐색 출발 위치를 홈으로 ({start[0]:.2f}, {start[1]:.2f})")  # 로그
                    break  # 다음
                await asyncio.sleep(0.5)  # 기다림

        e["phase"] = "spin"  # 2) 제자리에서 한 바퀴: 처음 지도를 넓게 채움
        for _ in range(36):  # 0.3초 × 36 = 약 11초 × 0.6 rad/s ≈ 1 바퀴
            bridge.auto_drive(0.0, 0.6)  # 왼쪽으로 회전 (0.5초 유효 → 0.3초마다 갱신)
            await asyncio.sleep(0.3)  # 기다림
        bridge.stop()  # 정지
        await asyncio.sleep(1.5)  # SLAM 이 지도를 갱신할 시간 (map_update_interval 1초)

        while True:  # 3) 반복: 프론티어 찾기 → 가장 가까운 곳으로
            if time.monotonic() - t0 > e["max_minutes"] * 60:  # 시간 제한
                e["phase"], e["message"] = "timeout", f'{e["max_minutes"]}분이 지나서 멈췄어요'  # 표시
                break  # 끝
            if bridge.manual:  # 사람이 수동 조작을 켰으면
                e["phase"], e["message"] = "stopped", "수동 조작이 켜져서 멈췄어요"  # 표시
                break  # 끝
            pose = bridge.get_map_pose()  # 지도 위 내 위치
            if pose is None:  # 모르면 (SLAM 멈춤)
                raise RuntimeError("지도 위 로봇 위치를 몰라요 (SLAM 확인)")  # 중단
            found = await asyncio.to_thread(bridge.find_frontiers)  # 프론티어 찾기 (계산은 별도 스레드)
            fronts, waiting, given_up = [], 0, 0  # 갈 곳, 다시 시도 기다리는 곳 수, 포기한 곳 수
            for f in found:  # 프론티어마다 거르기
                xy = (f["x"], f["y"])  # 좌표
                if any(math.dist(xy, v) <= VISITED_RADIUS for v in seen) or math.dist(xy, pose[:2]) <= 0.12:  # 다 본 곳 근처 · 지금 서 있는 곳(도착 허용 거리 안)
                    continue  # 뺌
                r = fail_of(xy)  # 실패 기록
                if r and r["n"] >= MAX_FAILS:  # 여러 번 실패한 곳
                    given_up += 1  # 포기
                elif r and time.monotonic() - r["t"] < RETRY_DELAY:  # 방금 실패한 곳
                    waiting += 1  # 조금 뒤에 다시
                else:  # 갈 수 있는 곳
                    fronts.append(f)  # 후보
            e["frontiers"], e["given_up"] = len(fronts) + waiting, given_up  # 남은 프론티어 수 (기다리는 곳 포함), 포기한 곳 수
            if not fronts:  # 지금 바로 갈 곳이 없으면
                if waiting:  # 다시 시도할 곳이 남아 있으면
                    e["phase"], e["goal"] = "waiting", None  # 표시
                    await asyncio.sleep(1)  # 잠깐 기다렸다가
                    continue  # 다시 찾기
                e["phase"], e["message"] = "done", "더 갈 곳이 없어요: 탐색 완료" + (f" (못 간 곳 {given_up}곳)" if given_up else "")  # 끝
                break  # 끝
            f = min(fronts, key=lambda f: math.dist((f["x"], f["y"]), pose[:2]))  # 가장 가까운 프론티어
            goal = (f["x"], f["y"])  # 목표 좌표
            e["phase"], e["goal"] = "moving", list(goal)  # 표시
            e["goals_sent"] += 1  # 보낸 목표 수
            bridge.nav_send(goal[0], goal[1], math.atan2(goal[1] - pose[1], goal[0] - pose[0]))  # Nav2 로 보내기 (도착 방향 = 가는 방향)
            t_goal = time.monotonic()  # 보낸 시각
            ok = False  # 이 목표를 다 봤는지 (도착 · 가는 길에 다 보임)
            backups = 0  # 이 목표에서 뒤로 뺀 횟수
            while True:  # 도착 · 실패 · 시간 초과 · "이미 다 보임" 까지
                await asyncio.sleep(1)  # 1초마다 확인
                if backups < UNSTICK_MAX and await unstick(bridge):  # 벽 앞에서 맴돌았으면 → 뒤로 뺐음
                    backups += 1  # 횟수
                    e["backups"] = e.get("backups", 0) + 1  # 전체 횟수 (대시보드 · 로그용)
                    bridge.nav_send(goal[0], goal[1], math.atan2(goal[1] - pose[1], goal[0] - pose[0]))  # 같은 목표로 다시
                    continue  # 계속 확인
                state = bridge.nav_status()["state"]  # Nav2 상태
                if state not in ("sending", "active"):  # 끝났으면 (succeeded · aborted · canceled · rejected)
                    ok = state == "succeeded"  # 도착했으면 성공
                    break  # 다음 목표
                if time.monotonic() - t_goal > GOAL_TIMEOUT:  # 너무 오래 걸리면
                    bridge.nav_cancel()  # 포기 (실패)
                    break  # 다음 목표
                if time.monotonic() - t_goal > 3:  # 3초 뒤부터: 가는 길에 이미 다 보였는지 확인
                    now = await asyncio.to_thread(bridge.find_frontiers)  # 다시 찾기
                    if not any(math.dist((g["x"], g["y"]), goal) < VISITED_RADIUS for g in now):  # 목표 근처 프론티어가 사라졌으면
                        bridge.nav_cancel()  # 끝까지 갈 필요 없음 → 다음 목표 (시간 절약)
                        ok = True  # 다 봤음
                        break  # 다음 목표
            if ok:  # 다 봤으면
                seen.append(goal)  # 다시 안 감
            else:  # 못 갔으면 → 기록해 두고 RETRY_DELAY 뒤 다시 시도 (MAX_FAILS 번까지)
                e["failed"] += 1  # 실패 수
                r = fail_of(goal)  # 이 근처의 이전 실패
                if r:  # 있으면
                    r["n"], r["t"] = r["n"] + 1, time.monotonic()  # 횟수 · 시각 갱신
                else:  # 처음 실패
                    fails.append({"xy": goal, "n": 1, "t": time.monotonic()})  # 새 기록

        if e["phase"] == "done":  # 4) 다 끝났으면 지도 자동 저장
            name = f"explore_{datetime.now():%Y%m%d_%H%M%S}"  # 파일 이름
            files = bridge.get_map_files(name)  # 내용
            if files:  # 지도가 있으면
                MAP_DIR.mkdir(parents=True, exist_ok=True)  # 폴더
                (MAP_DIR / f"{name}.pgm").write_bytes(files[0])  # 그림
                (MAP_DIR / f"{name}.yaml").write_text(files[1])  # 설정
                e["saved_map"] = name  # 저장한 이름
                task = asyncio.create_task(clean_after_explore(e, name))  # 다듬기는 따로 (홈 귀환을 늦추지 않게)
                _BG_TASKS.add(task)  # 잡아 둠
                task.add_done_callback(_BG_TASKS.discard)  # 끝나면 놓음
    except asyncio.CancelledError:  # POST /explore/stop
        e["phase"], e["message"] = "stopped", "사용자가 멈췄어요"  # 표시
    except Exception as ex:  # 그 밖의 문제 (핑키 연결 끊김 등)
        e["phase"], e["message"] = "error", str(ex)  # 표시
    finally:  # 어떻게 끝나든
        bridge.nav_cancel()  # 목표 취소 + 정지 (SLAM · Nav2 는 켜 둠 → 지도 유지)
        with bridge.lock:  # 자물쇠
            bridge.frontiers = []  # 지도 그림의 하늘색 점 지우기 (끝난 뒤 남아 있으면 헷갈림)
        e["running"], e["goal"] = False, None  # 끝
        e["elapsed_s"] = round(time.monotonic() - t0)  # 걸린 시간
        if AUTO_HOME and e["phase"] in ("done", "timeout") and go_home(robot_id, bridge):  # 19단계: 다 돌았으면 (멈춤 · 에러는 빼고) 홈으로
            e["message"] = (e["message"] + " · 🏠 홈으로 돌아가요").strip(" ·")  # 표시


@app.post("/robots/{robot_id}/explore/start")  # POST /robots/pinky1/explore/start: 자율 탐색 시작
async def explore_start(robot_id: str, max_minutes: float = 8.0):  # 바로 돌아옴 (탐색은 백그라운드), 진행은 GET /explore
    """자율 탐색 시작: (SLAM · Nav2 자동 켜기) → 제자리 한 바퀴 → 가장 가까운 프론티어로 이동 반복 → 없으면 정지 + data/maps/explore_<시각> 저장"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    battery_or_409(robot_id, bridge)  # 20단계: 배터리가 모자라면 시작 안 함
    if EXPLORE.get(robot_id, {}).get("running") or PATROL.get(robot_id, {}).get("running"):  # 이미 탐색 · 순찰 중이면 (19단계: 순찰도)
        raise HTTPException(status_code=409, detail="이미 탐색 · 순찰 중이에요.")  # 409
    if bridge.manual:  # 수동 조작 중이면
        raise HTTPException(status_code=409, detail="수동 조작이 켜져 있어요. 끄고 다시 시도하세요.")  # 409
    if not SIM and await shell_or_503(robot_shell.localization_running(ip)):  # 19단계: 공유 지도로 위치 추정 중이면 (탐색은 SLAM 을 켜서 /map 과 map→odom 이 싸움)
        raise HTTPException(status_code=409, detail="저장된 지도로 위치 추정 중이에요. 새 지도를 만들려면 위치 추정을 먼저 끄세요.")  # 409
    e = {"running": True, "phase": "starting", "message": "", "goal": None, "goals_sent": 0, "failed": 0,  # 상태 초기값
         "frontiers": None, "given_up": 0, "backups": 0, "saved_map": None, "max_minutes": max(1.0, min(max_minutes, 30.0)), "elapsed_s": 0}  # 시간 제한 1~30분
    e["task"] = asyncio.create_task(explore_loop(robot_id, ip, bridge, e))  # 백그라운드로 시작
    EXPLORE[robot_id] = e  # 저장
    return explore_info(robot_id)  # 지금 상태


@app.post("/robots/{robot_id}/explore/stop")  # POST /robots/pinky1/explore/stop: 자율 탐색 멈춤
async def explore_stop(robot_id: str):  # 목표 취소 + 정지 (SLAM · Nav2 는 켜 둠)
    """자율 탐색 멈춤 (지금까지 지도는 남음 → 저장 가능)"""  # docstring → Swagger 설명
    bridge = bridge_or_404(robot_id)  # ROS 노드
    e = EXPLORE.get(robot_id)  # 상태
    if e and e.get("running"):  # 돌고 있으면
        e["task"].cancel()  # 작업 취소 → explore_loop 의 finally 에서 정지
        try:  # 끝날 때까지
            await asyncio.wait_for(asyncio.shield(e["task"]), timeout=5)  # 최대 5초 기다림
        except (asyncio.CancelledError, asyncio.TimeoutError):  # 취소로 끝남 / 오래 걸림
            pass  # 괜찮음
    bridge.nav_cancel()  # 혹시 몰라 한 번 더 정지
    return explore_info(robot_id)  # 상태


@app.get("/robots/{robot_id}/explore")  # GET /robots/pinky1/explore: 탐색 진행 상황
def explore_status(robot_id: str):  # 단계 · 목표 · 남은 프론티어 수
    """탐색 진행: phase(starting · spin · moving · done · timeout · stopped · error), 보낸 목표 수, 실패 수, 남은 프론티어"""  # docstring → Swagger 설명
    bridge_or_404(robot_id)  # 없는 로봇이면 404
    return explore_info(robot_id)  # 상태


# ----------------------------------------------------------------- 19단계: 저장된 지도 순찰 (pinky1 탐색: 지도 전체를 돌며 둘러보기 → 홈)
PATROL: dict[str, dict] = {}  # 로봇마다 순찰 상태 {"task", "running", "phase", "done", "total", "failed", "message", "elapsed_s"}
APPROACH = os.environ.get("APPROACH", "1") == "1"  # 19단계: 순찰 중 처음 본 것은 다가가서 확인한 뒤 등록
APPROACH_STOP = float(os.environ.get("APPROACH_STOP", "0.20"))  # 초음파가 이 거리 [m] 이하가 되면 멈추고 등록 (21단계: 5 → 20 cm, 화재 · 요구조자에 너무 붙지 않게)
APPROACH_TRIES = int(os.environ.get("APPROACH_TRIES", "2"))  # 순찰 지점 하나에서 다가가기 실패를 몇 번까지 허용할지
APPROACH_AGREE = float(os.environ.get("APPROACH_AGREE", "0.15"))  # 멈출 때 초음파가 카메라 계산보다 이만큼 더 짧으면 물체가 아닌 것으로 봄 [m]
APPROACH_TIMEOUT = float(os.environ.get("APPROACH_TIMEOUT", "30"))  # 다가가기 최대 시간 [초]
APPROACH_SEEN = float(os.environ.get("APPROACH_SEEN", "1.5"))  # 22단계: 멈출 때 이 시간 [초] 안에 카메라 가운데에서 그 물체를 봤어야 등록 (YOLO 가 초당 6장쯤이라 넉넉히)
APPROACH_CENTER = float(os.environ.get("APPROACH_CENTER", "0.25"))  # 22단계: "화면 가운데" 로 보는 범위 [rad] (±14°, 초음파가 재는 정면 폭과 비슷하게)
APPROACH_BACK = float(os.environ.get("APPROACH_BACK", "0.10"))  # 등록한 뒤 뒤로 물러나는 거리 [m] (21단계: 20 cm 앞에서 멈추니까 0.15 → 0.10)
APPROACH_BACK_SPEED = float(os.environ.get("APPROACH_BACK_SPEED", "0.12"))  # 뒤로 물러나는 속도 [m/s] (21단계: 0.06 → 0.12, 포인트를 찍으면 빨리 빠져서 다음 목표로)
APPROACH_VIEW_BACK = float(os.environ.get("APPROACH_VIEW_BACK", "0.10"))  # pinky2 가 확인하러 설 자리: pinky1 이 멈춘 곳에서 이만큼 뒤 [m] (21단계: pinky1 이 20 cm 앞에서 멈추니까 0.25 → 0.10, 물체에서 약 30 cm)
KIND_KO_SERVER = {"fire": "화재", "person": "요구조자"}  # 로그용 이름
PATROL_VIEW = float(os.environ.get("PATROL_VIEW", "0.8"))  # 20단계: 순찰 지점을 고를 때 "카메라로 알아볼 수 있는 거리" [m] (작게 잡을수록 지점이 많아짐, YOLO 가 0.5~1 m 에서 잘 봄)
LOOK_TURNS = int(os.environ.get("LOOK_TURNS", "4"))  # 순찰 지점마다 둘러볼 방향 수 (4 = 90° 씩)
LOOK_PAUSE = float(os.environ.get("LOOK_PAUSE", "2.5"))  # 방향마다 멈춰서 보는 시간 [초] (회전 직후 2초는 발견 보고를 무시하므로 그보다 길게)


async def turn_by(bridge, angle: float, speed: float = 0.8, timeout: float = 8.0):  # 제자리에서 angle [rad] 만큼 돌기 (+ 왼쪽 · - 오른쪽, odom 방향으로 확인)
    start = bridge.pose[2] if bridge.pose else None  # 시작 방향
    t0 = time.monotonic()  # 시작 시각
    sign = 1.0 if angle >= 0 else -1.0  # 방향
    while start is not None and abs(angle) > 0.03 and time.monotonic() - t0 < timeout:  # 시간 안에서 (아주 작은 각도는 안 돎)
        turned = ((bridge.pose[2] - start) * sign) % (2 * math.pi)  # 그쪽으로 돈 각도 (0 ~ 2π)
        if turned >= abs(angle) - 0.03 and turned < math.pi * 1.9:  # 다 돌았으면 (한 바퀴 가까이는 "덜 돎" 이 아니라 반대로 살짝 돈 것)
            break  # 끝
        bridge.auto_drive(0.0, sign * (speed if abs(angle) - turned > 0.3 else 0.4))  # 회전 (끝에서 천천히, 0.5초 유효 → 0.1초마다 갱신)
        await asyncio.sleep(0.1)  # 기다림
    bridge.stop()  # 정지


def latest_box(robot_id: str, kind: str):  # 19단계: 감지 서버의 최신 장면에서 그 종류의 가장 확실한 박스 → (bearing, below) 또는 None
    try:  # 감지 서버가 꺼져 있을 수 있으니
        d = requests.get(f"{DETECTOR_URL}/robots/{robot_id}/detections", timeout=1).json()  # 최신 결과
    except (requests.RequestException, ValueError):  # 실패
        return None  # 모름
    labels = PERSON_LABELS if kind == "person" else FIRE_LABELS  # 그 종류 이름표
    found = [b for b in d.get("boxes", []) if b["label"] in labels]  # 그 종류 박스들
    if not found or not d.get("size") or time.time() - d.get("updated", 0) > 1.0:  # 없거나 오래된 장면
        return None  # 모름
    w, h = d["size"]  # 장면 크기
    b = max(found, key=lambda b: b["conf"])["box"]  # 가장 확실한 박스
    bearing = (0.5 - (b[0] + b[2]) / 2 / w) * d["hfov"]  # 화면 가운데 = 0, 왼쪽 +
    below = math.atan((b[3] / h - 0.5) * 2 * math.tan(d["hfov"] / 2) * h / w)  # 아랫변 각도 (감지 서버와 같은 식)
    return bearing, below  # 결과


async def alert_found(robot_id: str, kind: str):  # 20단계: 화재 · 요구조자를 확인했을 때 그 로봇이 알림 — 부저 + LED 램프 (화재: 사이렌 · 빨강/파랑, 요구조자: 딩동 · 초록) + LCD 화면
    kind = getattr(kind, "value", kind)  # IncidentKind.FIRE → "fire" (Enum 을 글자에 그대로 넣으면 "IncidentKind.FIRE" 가 돼서 LCD 가 못 알아봄)
    name, seconds = EFFECTS.get(kind, (None, 0.0))  # 스크립트 이름, 길이
    ip = ROBOT_IPS.get(robot_id)  # IP
    if SIM or name is None or not ip:  # 시뮬레이션 · 모르는 종류
        return  # 안 함
    lcd(robot_id, f"{kind} {int(seconds)} search")  # LCD: 발견 화면을 알림 길이만큼 → 다시 탐색 중
    threading.Thread(target=voice.speak, args=(f"found_{kind}",), daemon=True).start()  # 21단계: "요구조자 발견!" · "화재상황 발견!" (노트북 스피커, 말하는 동안 순찰은 이어 감)
    if not ACT_EFFECTS:  # 부저 · LED 를 안 쓰면
        return  # 화면만
    try:  # 알림이 안 돼도 순찰은 계속
        await robot_shell.play_script(ip, name)  # 부저 · LED 시작 (끝날 때까지 기다리지 않음 → 알림이 울리는 동안 순찰을 이어 감)
    except robot_shell.ShellError as ex:  # 연결 실패
        print(f"[탐색] {robot_id} 발견 알림({name}) 실패: {ex}")  # 로그


async def approach(robot_id: str, bridge, e: dict, req: dict) -> str:  # 19단계: 발견한 것을 화면 가운데에 두고 초음파 APPROACH_STOP 까지 다가가서 등록 → 결과 글자
    e["phase"] = "approaching"  # 표시
    bridge.nav_cancel()  # 가던 목표 멈춤
    await asyncio.sleep(0.3)  # 멈출 시간
    await turn_by(bridge, req["bearing"])  # 물체 쪽으로 돌기
    t0 = last_seen = time.monotonic()  # 시작 · 마지막으로 본 시각
    last_centered = 0.0  # 22단계: 마지막으로 화면 가운데에서 본 시각 (아직 없음)
    reached = False  # 도착했는지
    cam_d = None  # 마지막으로 카메라로 계산한 물체 앞면까지 거리 [m] (초음파와 비교용)
    while time.monotonic() - t0 < APPROACH_TIMEOUT:  # 시간 안에서
        us = bridge.ultrasonic()  # 초음파 [m]
        box = await asyncio.to_thread(latest_box, robot_id, req["kind"])  # 카메라로 다시 확인
        if box is not None:  # 보이면
            last_seen = time.monotonic()  # 기억
            if abs(box[0]) < APPROACH_CENTER:  # 화면 가운데 근처에 있으면
                last_centered = last_seen  # 22단계: "정면에 보임" 시각 (초음파가 재는 것이 그 물체인지 확인용)
            d = object_distance(box[0], box[1], None)  # 카메라로 계산한 물체 가운데까지
            if d is not None and box[1] < 0.45:  # 아랫변이 화면 안에 있을 때만 (너무 가까우면 잘려서 틀림)
                cam_d = d - US_X - OBJECT_DEPTH  # 초음파와 같은 기준 (센서 → 물체 앞면)
        if us is not None and us <= APPROACH_STOP:  # 초음파가 멈출 거리(20 cm) 이하
            if cam_d is not None and cam_d > us + APPROACH_AGREE:  # 카메라로는 아직 먼데 초음파만 가까우면 → 앞을 막은 벽 끝 · 다른 물체를 잰 것
                bridge.stop()  # 정지
                return f"확인 실패 (초음파 {us:.2f} m 인데 카메라로는 {cam_d:.2f} m: 사이에 벽)"  # 등록 안 함
            if time.monotonic() - last_centered > APPROACH_SEEN:  # 22단계: 방금까지 화면 가운데에 그 물체가 보이지 않았으면 → 초음파가 잰 것은 물체가 아님 (실제로 벽 끝 모서리를 화재로 등록했음: 20 cm 에서 멈추니 벽이 먼저 걸림)
                bridge.stop()  # 정지
                return f"확인 실패 (초음파 {us:.2f} m 인데 카메라 가운데에 안 보임: 벽 · 다른 물체)"  # 등록 안 함
            reached = True  # 도착
            break  # 끝
        if us is None and box is not None:  # 초음파가 없는 로봇이면 카메라 거리로 대신
            d = object_distance(box[0], box[1], None)  # 물체 가운데까지
            if d is not None and d <= US_X + APPROACH_STOP + OBJECT_DEPTH + 0.03:  # 충분히 가까우면
                reached = True  # 도착
                break  # 끝
        if time.monotonic() - last_seen > (5.0 if us is not None and us < 0.25 else 3.0):  # 안 보인 지 오래 (아주 가까우면 카메라에 안 담길 수 있어서 더 기다림)
            break  # 잘못 본 것 → 포기
        front = bridge.range_at(0.0, half_width=0.25)  # 앞쪽 라이다 (벽)
        if front is not None and front < 0.10:  # 벽에 너무 가까우면
            break  # 포기 (물체가 아니라 벽 쪽)
        if box is not None and abs(box[0]) > 0.12:  # 화면 가운데(±7°)에서 벗어나 있으면 → 제자리에서 먼저 돌기 (돌면서 가면 옆 벽에 막히고 초음파가 벽을 잼)
            bridge.auto_drive(0.0, 0.4 if box[0] > 0 else -0.4)  # 그쪽으로 회전만
        else:  # 가운데에 있거나 (아주 가까워서) 안 보이면 → 앞으로
            turn = max(-0.3, min(0.3, 1.5 * box[0])) if box is not None else 0.0  # 살짝 맞추기
            speed = 0.05 if us is None or us > APPROACH_STOP + 0.10 else 0.03  # 멈출 거리 10 cm 앞부터 천천히
            bridge.auto_drive(speed, turn)  # 앞으로
        await asyncio.sleep(0.1)  # 0.1초마다
    bridge.stop()  # 정지
    if not reached:  # 못 감
        return "확인 실패 (안 보이거나 막힘)"  # 결과
    await asyncio.sleep(0.5)  # 멈춘 뒤 측정 안정
    pose = bridge.get_map_pose()  # 지도 위 위치
    us = bridge.ultrasonic()  # 다시 재기
    dist = US_X + (us if us is not None and math.isfinite(us) else APPROACH_STOP) + OBJECT_DEPTH  # 로봇 가운데 → 물체 가운데
    x, y, th = pose  # 위치 · 방향
    report = FireCreate(  # 가까이서 잰 위치로 등록
        robot_id=robot_id, confidence=req["confidence"], kind=req["kind"],  # 누가 · 확실성 · 무엇을
        position={"x": round(x + dist * math.cos(th), 3), "y": round(y + dist * math.sin(th), 3)},  # 물체 위치 (정면 초음파 거리)
        view=Pose(x=round(x - APPROACH_VIEW_BACK * math.cos(th), 3), y=round(y - APPROACH_VIEW_BACK * math.sin(th), 3), theta=round(th, 3)),  # pinky2 는 조금 뒤에서 같은 방향으로 봄 (부딪히지 않게)
    )  # 끝
    fire, created = register_incident(report, verified=True)  # 등록 (바로 출동 대상)
    e["found"] = e.get("found", 0) + 1  # 확인한 수
    await alert_found(robot_id, req["kind"])  # 20단계: 발견 알림 (부저 · LED 램프 · LCD)
    for _ in range(max(1, round(APPROACH_BACK / APPROACH_BACK_SPEED / 0.1))):  # 21단계: 빠르게 뒤로 물러나기 (돌 때 부딪히지 않게 + 바로 다음 목표로)
        rear = bridge.min_range(math.pi, 0.7)  # 뒤쪽(±40°) 라이다 거리
        if rear is not None and rear < 0.16:  # 뒤가 막혀 있으면 (엉덩이 7.5 cm + 여유)
            break  # 그만
        bridge.auto_drive(-APPROACH_BACK_SPEED, 0.0)  # 뒤로
        await asyncio.sleep(0.1)  # 0.1초마다
    bridge.stop()  # 정지
    return f'#{fire.id} {KIND_KO_SERVER.get(req["kind"], req["kind"])} 확인 ({us:.3f} m)' if us is not None else f"#{fire.id} 확인"  # 결과


async def handle_approach(robot_id: str, bridge, e: dict) -> bool:  # 19단계: 다가가기 요청이 있으면 처리 → 처리했으면 True
    req = e.get("approach")  # 요청
    if req is None:  # 없음
        return False  # 그대로
    try:  # 끝나면 꼭 요청 비우기
        e["last_check"] = await approach(robot_id, bridge, e, req)  # 다가가서 확인
        if e["last_check"].startswith("확인 실패"):  # 실패면
            e["tries"] = e.get("tries", 0) + 1  # 이 순찰 지점의 실패 수
        print(f"[탐색] {robot_id} {e['last_check']}")  # 로그
    finally:  # 어떻게 끝나든
        e["approach"] = None  # 다음 요청 받기
    return True  # 처리함


async def patrol_loop(robot_id: str, bridge, e: dict):  # 순찰 본체 (백그라운드)
    t0 = time.monotonic()  # 시작 시각
    try:  # 끝나면 꼭 멈추기
        pose = bridge.get_map_pose()  # 지도 위 내 위치
        if pose is not None and robot_id not in HOMES:  # 홈이 없으면 → 출발 위치를 홈으로 (다 돌면 여기로 돌아옴)
            set_home(robot_id, *pose)  # 홈 저장
            print(f"[홈] {robot_id} 순찰 출발 위치를 홈으로 ({pose[0]:.2f}, {pose[1]:.2f})")  # 로그
        lcd(robot_id, "search")  # LCD: 탐색 중
        await asyncio.to_thread(voice.speak, "search")  # 20단계: "탐색을 시작합니다." (노트북 스피커, 말이 끝난 뒤 출발)
        todo = await asyncio.to_thread(bridge.patrol_points_cover, pose[:2], PATROL_VIEW) if pose else []  # 20단계: 순찰 지점들 — 카메라가 보는 거리(PATROL_VIEW) 로 경기장 전체가 보이게 고름 (적은 지점으로)
        if not todo:  # 못 골랐으면 (위치를 모르는 등)
            todo = await asyncio.to_thread(bridge.patrol_points, start=pose[:2] if pose else None)  # 예전 방식: 45 cm 칸마다 한 지점
        e["total"] = len(todo)  # 전체 수
        while todo:  # 남은 지점이 있는 동안
            if bridge.manual:  # 사람이 수동 조작을 켰으면
                e["phase"], e["message"] = "stopped", "수동 조작이 켜져서 멈췄어요"  # 표시
                return  # 끝 (홈으로 안 감)
            pose = bridge.get_map_pose() or pose  # 지금 위치
            nxt = min(todo, key=lambda q: math.dist((q["x"], q["y"]), pose[:2]))  # 가장 가까운 곳부터
            todo.remove(nxt)  # 목록에서 뺌
            e["tries"] = 0  # 19단계: 새 순찰 지점 → 다가가기 실패 수 처음부터
            e["goal_backups"] = 0  # 새 지점 → 뒤로 빼기 횟수 처음부터
            e["phase"], e["goal"] = "moving", [nxt["x"], nxt["y"]]  # 표시
            if math.dist((nxt["x"], nxt["y"]), pose[:2]) > 0.15:  # 이미 그 자리가 아니면 이동
                bridge.nav_send(nxt["x"], nxt["y"], math.atan2(nxt["y"] - pose[1], nxt["x"] - pose[0]))  # Nav2 로 (도착 방향 = 가는 방향)
                t_goal = time.monotonic()  # 보낸 시각
                while True:  # 도착 · 실패 · 시간 초과까지
                    await asyncio.sleep(0.5)  # 0.5초마다 확인
                    if await handle_approach(robot_id, bridge, e):  # 19단계: 가는 길에 발견 → 다가가서 확인한 뒤
                        e["phase"] = "moving"  # 다시 이동
                        bridge.nav_send(nxt["x"], nxt["y"], 0.0)  # 같은 지점으로 다시
                        t_goal = time.monotonic()  # 시간 다시
                        continue  # 계속 확인
                    if e.get("goal_backups", 0) < UNSTICK_MAX and await unstick(bridge):  # 벽 앞에서 맴돌았으면 → 뒤로 뺐음
                        e["goal_backups"] = e.get("goal_backups", 0) + 1  # 이 지점에서 뺀 횟수
                        e["backups"] = e.get("backups", 0) + 1  # 전체 횟수
                        bridge.nav_send(nxt["x"], nxt["y"], math.atan2(nxt["y"] - pose[1], nxt["x"] - pose[0]))  # 같은 지점으로 다시
                        continue  # 계속 확인
                    state = bridge.nav_status()["state"]  # Nav2 상태
                    if state not in ("sending", "active"):  # 끝남
                        break  # 다음
                    if time.monotonic() - t_goal > GOAL_TIMEOUT:  # 너무 오래 걸림
                        bridge.nav_cancel()  # 포기
                        state = "timeout"  # 실패로
                        break  # 다음
                if state != "succeeded":  # 못 갔으면
                    e["failed"] += 1  # 실패 수
                    e["done"] += 1  # 처리한 수
                    continue  # 둘러보지 않고 다음
            e["phase"] = "looking"  # 둘러보기
            for k in range(LOOK_TURNS):  # 방향마다
                t_look = time.monotonic()  # 멈춘 시각
                while time.monotonic() - t_look < LOOK_PAUSE:  # 멈춰서 보기 (감지 서버가 이때 발견을 보고함)
                    await asyncio.sleep(0.1)  # 0.1초마다
                    if await handle_approach(robot_id, bridge, e):  # 19단계: 보이면 다가가서 확인
                        break  # 다음 방향 (다가간 만큼 자리가 바뀌었어도 그대로 이어서 둘러봄)
                e["phase"] = "looking"  # 표시
                if k < LOOK_TURNS - 1:  # 마지막 방향 뒤에는 안 돎
                    await turn_by(bridge, 2 * math.pi / LOOK_TURNS)  # 다음 방향으로
            e["done"] += 1  # 처리한 수
        e["phase"], e["message"] = "done", f'순찰 완료: {e["total"]}곳 (실패 {e["failed"]})'  # 끝
    except asyncio.CancelledError:  # POST /patrol/stop
        e["phase"], e["message"] = "stopped", "사용자가 멈췄어요"  # 표시
    except Exception as ex:  # 그 밖의 문제
        e["phase"], e["message"] = "error", str(ex)  # 표시
    finally:  # 어떻게 끝나든
        bridge.nav_cancel()  # 목표 취소 + 정지
        e["running"], e["goal"] = False, None  # 끝
        e["elapsed_s"] = round(time.monotonic() - t0)  # 걸린 시간
        if AUTO_HOME and e["phase"] == "done" and go_home(robot_id, bridge):  # 다 돌았으면 홈으로
            e["message"] += " · 🏠 홈으로 돌아가요"  # 표시
        else:  # 멈춤 · 에러 · 홈으로 못 감
            lcd(robot_id, "idle")  # LCD: 기본 표정


def patrol_info(robot_id: str) -> dict:  # 순찰 상태 (task 는 빼고)
    e = PATROL.get(robot_id)  # 상태
    if e is None:  # 한 번도 안 했으면
        return {"robot_id": robot_id, "running": False, "phase": "idle", "done": 0, "total": 0, "failed": 0, "message": "", "goal": None, "elapsed_s": 0}  # 기본
    out = {k: v for k, v in e.items() if k not in ("task", "t0")}  # 복사
    if e["running"]:  # 도는 중이면
        out["elapsed_s"] = round(time.monotonic() - e["t0"])  # 지금까지 걸린 시간
    return {"robot_id": robot_id, **out}  # 결과


@app.post("/robots/{robot_id}/patrol/start")  # POST /robots/pinky1/patrol/start: 저장된 지도 순찰 시작
async def patrol_start(robot_id: str):  # 바로 돌아옴 (순찰은 백그라운드)
    """지금 지도의 빈 곳을 0.45 m 칸으로 나눠 칸마다 한 지점 → 가까운 곳부터 Nav2 로 가서 네 방향 둘러보기 → 다 돌면 홈"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    battery_or_409(robot_id, bridge)  # 20단계: 배터리가 모자라면 시작 안 함
    if PATROL.get(robot_id, {}).get("running") or EXPLORE.get(robot_id, {}).get("running"):  # 이미 도는 중
        raise HTTPException(status_code=409, detail="이미 탐색 · 순찰 중이에요.")  # 409
    if bridge.manual:  # 수동 조작 중
        raise HTTPException(status_code=409, detail="수동 조작이 켜져 있어요. 끄고 다시 눌러 주세요.")  # 409
    if bridge.busy():  # 포인트 이동 중
        raise HTTPException(status_code=409, detail="포인트로 가는 중이에요. 끝나거나 지운 뒤 눌러 주세요.")  # 409
    if bridge.get_map_pose() is None:  # 지도 위 위치 모름
        raise HTTPException(status_code=409, detail="지도 위 위치를 몰라요. 저장된 지도로 위치 추정(또는 SLAM)을 먼저 켜세요.")  # 409
    if not (await nav2_up(ip, bridge)):  # Nav2 꺼짐
        raise HTTPException(status_code=409, detail="Nav2 가 꺼져 있어요. Nav2 를 먼저 켜세요.")  # 409
    e = {"running": True, "phase": "starting", "done": 0, "total": 0, "failed": 0, "message": "", "goal": None, "elapsed_s": 0, "t0": time.monotonic()}  # 상태
    e["task"] = asyncio.create_task(patrol_loop(robot_id, bridge, e))  # 시작
    PATROL[robot_id] = e  # 저장
    return patrol_info(robot_id)  # 상태


@app.post("/robots/{robot_id}/patrol/stop")  # POST /robots/pinky1/patrol/stop: 순찰 멈춤
async def patrol_stop(robot_id: str):  # 그 자리에서 멈춤
    """순찰 멈춤 (홈으로 가지 않고 그 자리에 섬)"""  # docstring → Swagger 설명
    bridge_or_404(robot_id)  # 로봇 확인
    e = PATROL.get(robot_id)  # 상태
    if e and e["running"]:  # 도는 중이면
        e["task"].cancel()  # 취소
        try:  # 끝날 때까지
            await e["task"]  # 기다림
        except asyncio.CancelledError:  # 취소 예외는 정상
            pass  # 무시
    return patrol_info(robot_id)  # 상태


@app.get("/robots/{robot_id}/patrol")  # GET /robots/pinky1/patrol: 순찰 진행 상황
def patrol_status(robot_id: str):  # 처리한 수 / 전체 수
    """순찰 진행: phase(starting · moving · looking · done · stopped · error), done / total, failed"""  # docstring → Swagger 설명
    bridge_or_404(robot_id)  # 로봇 확인
    return patrol_info(robot_id)  # 상태


# ----------------------------------------------------------------- 18단계: 발견 → 지도 표시 → 출동 (가까운 곳부터 반시계) → 확인 · 음성 → 30초 뒤 다음
DETECTOR_URL = os.environ.get("PINKY_DETECTOR_URL", "http://127.0.0.1:8001")  # YOLO 감지 서버 주소 (detector/detector.py)
REPORT_MAX = float(os.environ.get("REPORT_MAX", "1.2"))  # 물체가 이보다 멀면 등록하지 않음 (가까이 가서 다시 보이면 그때 등록, 멀수록 위치가 부정확)
CAMERA_HEIGHT = float(os.environ.get("CAMERA_HEIGHT", "0.059"))  # 카메라 높이 [m] (URDF 0.063, 시뮬에서 인형까지 5개 거리로 맞춘 값 → 오차 0.4 cm)
CAMERA_PITCH = float(os.environ.get("CAMERA_PITCH", "0.142"))  # 카메라가 아래로 숙인 각도 [rad] (URDF 0.14 = 8°, 같은 방법으로 맞춘 값)
CAMERA_X = float(os.environ.get("CAMERA_X", "0.033"))  # 카메라가 로봇 가운데보다 앞에 있는 거리 [m]
OBJECT_DEPTH = float(os.environ.get("OBJECT_DEPTH", "0.04"))  # 박스 아랫변(물체 앞쪽 끝) → 물체 가운데까지 [m]
STILL_SECONDS = float(os.environ.get("STILL_SECONDS", "2.0"))  # 최근 이만큼 돌았으면 보고 무시 [초] (PC 가 바쁘면 카메라 장면이 1초 넘게 늦게 와서 1.0 → 2.0)
DISPATCH_MIN_SEEN = int(os.environ.get("DISPATCH_MIN_SEEN", "2"))  # 이만큼 이상 보고된 발견 지점만 출동 (한 번만 보인 건 오탐일 수 있음)
US_X = float(os.environ.get("US_X", "0.027"))  # 초음파 센서가 로봇 가운데보다 앞에 있는 거리 [m] (핑키 URDF)
US_BEARING = float(os.environ.get("US_BEARING", "0.17"))  # 물체가 화면 가운데 이 각도 안(약 ±10°)에 있을 때만 초음파를 씀 [rad] (빔 ±15° 안쪽)
US_AGREE = float(os.environ.get("US_AGREE", "0.2"))  # 초음파 거리가 카메라 계산과 이만큼 안으로 맞아야 씀 [m] (빔 옆 벽 모서리를 잰 값 거르기)
LIDAR_AGREE = float(os.environ.get("LIDAR_AGREE", "0.15"))  # 라이다 거리가 카메라 계산과 이만큼 안으로 맞으면 라이다를 씀 (사람처럼 키 큰 물체) [m]
ACT_SECONDS = float(os.environ.get("ACT_SECONDS", "3"))  # 조치(음성 + 로봇 사이렌 · LED) 가 끝난 뒤 그 자리에서 기다리는 시간 [초] (20단계: 30 → 3, 조치 표시가 생겨서 가만히 기다릴 필요가 줄어듦)
EFFECTS = {"fire": ("siren", 10.0), "person": ("rescue", 6.0)}  # 20단계: 종류 → (핑키에서 실행할 스크립트 app/robot_scripts/<이름>.py, 길이 [초]) — 화재: 사이렌 + 빨강/파랑 LED, 요구조자: 딩동 + 초록 LED
ACT_EFFECTS = os.environ.get("ACT_EFFECTS", "1") == "1"  # 조치할 때 로봇 부저 · LED 를 쓸지 (0 = 음성만)
CHECK_SECONDS = float(os.environ.get("CHECK_SECONDS", "6"))  # 도착해서 pinky2 카메라로 확인하는 최대 시간 [초]
PERSON_LABELS = set(os.environ.get("PERSON_LABELS", "Emergency").split(","))  # 요구조자로 보는 YOLO 이름표 (Normal = 서 있는 사람은 제외)
FIRE_LABELS = set(os.environ.get("FIRE_LABELS", "fire").split(","))  # 화재로 보는 YOLO 이름표
SPEAK_ORDER = (IncidentKind.PERSON, IncidentKind.FIRE)  # 둘 다 보이면 사람 먼저 말함 (인명 우선)


def sync_markers():  # 발견 지점을 모든 로봇 지도 그림에 넘겨 주기 (바뀔 때마다)
    with FIRES_LOCK:  # 자물쇠
        markers = [  # 지도 그림용 간단한 목록
            {"kind": f.kind.value, "x": f.position.x, "y": f.position.y, "active": f.status in ACTIVE_FIRE}  # 종류 · 위치 · 진행 중인지
            for f in FIRES  # 지점마다
        ]  # 목록 끝
    for node, _ in app.state.bridges.values():  # 로봇마다
        node.markers = markers  # 바꿔 끼우기 (목록을 통째로 바꾸니 자물쇠 없이도 안전)


def assign_incident(robot_id: str, fire: FirePoint) -> dict:  # 발견 지점 1개를 출동 로봇의 포인트로 추가
    target = fire.view or Pose(x=fire.position.x, y=fire.position.y, theta=0.0)  # 발견한 로봇이 서 있던 자리 (없으면 물체 위치)
    theta = fire.view.theta if fire.view else None  # 그때 바라보던 방향 → 도착하면 같은 장면이 카메라에 보임
    x, y = bridge_or_404(robot_id).nudge_clear(target.x, target.y)  # 21단계: 그 자리가 벽에 너무 가까우면 (Nav2 가 경로를 못 만듦) 근처의 넓은 자리로
    if (x, y) != (target.x, target.y):  # 옮겼으면
        theta = math.atan2(fire.position.y - y, fire.position.x - x)  # 옮긴 자리에서 물체를 바라보는 방향으로
        print(f"[출동] #{fire.id} 목표를 벽에서 떨어진 자리로 ({target.x}, {target.y}) → ({x}, {y})")  # 로그
    point = bridge_or_404(robot_id).add_point(x, y, theta=theta, kind=fire.kind.value, ref=fire.id)  # 포인트 추가
    with FIRES_LOCK:  # 자물쇠
        fire.status = FireStatus.ASSIGNED  # 출동
        fire.assigned_robot = robot_id  # 맡은 로봇
    sync_markers()  # 지도 갱신
    return point  # 추가된 포인트


def fire_by_id(fire_id: int | None) -> FirePoint | None:  # 번호로 지점 찾기 (없으면 None)
    with FIRES_LOCK:  # 자물쇠
        return next((f for f in FIRES if f.id == fire_id), None)  # 찾기


def object_distance(bearing: float, below: float | None, lidar: float | None, us: float | None = None) -> float | None:  # 로봇 가운데 → 물체 가운데 거리 [m], 모르면 None (us: 초음파 [m])
    """촛불 · 쓰러진 사람은 라이다(높이 12.5 cm) 보다 낮아서 라이다가 그 뒤 벽까지 잼 → 카메라로 본 바닥 위치로 거리 계산"""  # 설명
    camera = None  # 카메라로 계산한 거리
    if below is not None:  # 감지 서버가 박스 아랫변 각도를 보냈으면
        down = CAMERA_PITCH + below  # 바닥에 닿은 곳을 내려다보는 각도 (수평 기준)
        if down > 0.03:  # 수평선 근처(1.7° 이하) 는 아주 조금만 틀려도 거리가 크게 틀려서 버림
            ahead = CAMERA_X + CAMERA_HEIGHT / math.tan(down) + OBJECT_DEPTH  # 로봇 가운데 → 물체 가운데 (앞 방향)
            camera = ahead / max(math.cos(bearing), 0.5)  # 옆으로 비껴 있으면 그만큼 더 멂
    if lidar is not None and camera is not None and abs(lidar - camera) <= LIDAR_AGREE:  # 라이다도 그 물체를 맞혔으면 (키 큰 물체)
        return lidar  # 라이다가 더 정확
    if lidar is not None and camera is not None and camera > lidar + LIDAR_AGREE:  # 물체가 라이다로 잰 벽보다 뒤에 있다고 나오면
        return None  # 벽 너머는 카메라에 안 보임 → 잘못 본 것 (회전 중 늦게 온 장면 · 오탐) → 등록 안 함
    if us is not None and math.isfinite(us) and abs(bearing) <= US_BEARING:  # 19단계: 물체가 화면 가운데 (초음파 빔 안) 이고 초음파가 뭔가 맞혔으면
        sonic = (US_X + us + OBJECT_DEPTH) / max(math.cos(bearing), 0.5)  # 초음파로 잰 물체 가운데까지 (초음파는 앞면까지 잼)
        if camera is None or abs(sonic - camera) <= US_AGREE:  # 카메라 계산과 맞으면 (아니면 빔 옆의 벽 · 다른 물체를 잰 것)
            return sonic  # 초음파가 더 정확 (직접 잰 거리)
    if camera is not None:  # 카메라 계산이 있으면
        return camera  # 그것을 씀 (라이다는 물체 뒤 벽을 쟀을 수 있음)
    return lidar  # 감지 서버가 아랫변 각도를 안 보냄 (예전 버전) → 라이다만


@app.post("/robots/{robot_id}/sightings", response_model=FirePoint)  # POST /robots/pinky1/sightings: "지금 카메라에 보여요" (감지 서버가 보냄)
def report_sighting(robot_id: str, body: Sighting):  # body: {"kind": "fire", "confidence": 0.8, "bearing": 0.1}
    """감지 서버가 보낸 발견을 지도 좌표로 바꿔서 등록. 위치 = 로봇 위치 + 그 방향으로 거리 (카메라로 본 바닥까지 거리, 라이다가 맞으면 라이다).
    REPORT_MAX 보다 멀거나 거리를 모르면 등록하지 않음 (409) → 가까이 가서 다시 보이면 그때 등록"""  # docstring → Swagger 설명
    bridge = bridge_or_404(robot_id)  # ROS 노드
    pose = bridge.get_map_pose()  # 지도 위 로봇 위치
    if pose is None:  # SLAM · 위치 추정이 안 돌고 있으면
        raise HTTPException(status_code=409, detail=f"{robot_id} 의 지도 위 위치를 몰라요 (SLAM 이나 위치 추정을 켜세요).")  # 409
    if bridge.moved_recently(window=STILL_SECONDS):  # 최근 STILL_SECONDS 초 동안 돌았으면 (카메라 장면이 위치보다 늦게 와서 방향이 어긋남 → 같은 불이 두 번 생김, 천천히 직진은 괜찮음)
        raise HTTPException(status_code=409, detail="움직이는 중이라 위치가 부정확해서 건너뛰었어요.")  # 409 (멈췄을 때 다시 보고됨)
    dist = object_distance(body.bearing, body.below, bridge.range_at(body.bearing), bridge.ultrasonic())  # 그 방향 물체까지 거리 (19단계: 초음파도)
    patrol = PATROL.get(robot_id)  # 19단계: 순찰 중이면
    working = (patrol and patrol["running"]) or EXPLORE.get(robot_id, {}).get("running") or bridge.manual  # 순찰 · 탐색 · 수동 조작 중인지
    if not working and heading_home(robot_id, bridge):  # 20단계: 일을 끝내고 홈으로 가는 중 · 홈에 서 있을 때
        raise HTTPException(status_code=409, detail="홈으로 돌아가는 중이라 등록하지 않아요 (다가가서 확인하지 않은 것).")  # 409 (순찰이 끝난 뒤 스쳐 본 것 · 홈에서 벽을 잘못 본 것이 출동 목록에 들어가지 않게)
    seen_robot = other_robot_at(robot_id, pose, pose[2] + body.bearing)  # 21단계: 그 방향에 다른 로봇이 있는지
    if seen_robot:  # 있으면
        raise HTTPException(status_code=409, detail=f"그 방향에 {seen_robot} 가 있어서 등록하지 않아요 (로봇을 잘못 본 것).")  # 409
    again = known_incident_at(bridge, pose, pose[2] + body.bearing, body.kind, dist)  # 21단계: 그 방향에 이미 등록한 같은 종류가 있는지
    if again is not None:  # 있으면 (다시 본 것)
        with FIRES_LOCK:  # 자물쇠
            again.seen_count += 1  # 본 횟수만 +1
            again.last_seen = datetime.now()  # 마지막으로 본 시각
        return again  # 그 지점 (새로 다가가지 않음)
    if APPROACH and patrol and patrol["running"]:  # 처음 본 것은 바로 등록하지 않고 APPROACH_STOP (20 cm) 까지 다가가서 확인
        x, y, th = pose  # 로봇 위치 · 방향
        if dist is not None:  # 대략 위치를 알면 → 이미 등록된 것인지 확인
            guess = Point(x=x + dist * math.cos(th + body.bearing), y=y + dist * math.sin(th + body.bearing))  # 대략 위치
            with FIRES_LOCK:  # 자물쇠
                known = find_nearby_fire(guess, body.kind)  # 같은 종류가 0.5 m 안에 있는지
            if known is not None:  # 이미 확인한 것
                with FIRES_LOCK:  # 자물쇠
                    known.seen_count += 1  # 본 횟수만 +1 (위치는 가까이서 잰 값 유지)
                    known.last_seen = datetime.now()  # 마지막으로 본 시각
                return known  # 그 지점
        if patrol.get("tries", 0) >= APPROACH_TRIES:  # 이 순찰 지점에서 이미 여러 번 실패 (같은 것을 계속 다시 요청하는 반복 방지)
            raise HTTPException(status_code=409, detail="이 자리에서는 더 다가가지 않아요 (실패 반복).")  # 409
        if patrol.get("approach") is None:  # 다가가는 중이 아니면 → 요청 (순찰 루프가 멈추고 처리)
            patrol["approach"] = {"kind": body.kind, "bearing": body.bearing, "confidence": body.confidence}  # 요청
        raise HTTPException(status_code=409, detail=f"가까이 가서 확인할게요 (초음파 {APPROACH_STOP * 100:.0f} cm).")  # 409 (아직 등록 안 함)
    if dist is None or dist > REPORT_MAX:  # 모르거나 너무 멀면
        raise HTTPException(status_code=409, detail="물체가 멀어서 위치가 부정확해요. 가까이 가서 다시 보이면 등록해요.")  # 409 (예전처럼 앞 0.5 m 로 가정하면 엉뚱한 곳에 지점이 생김)
    x, y, th = pose  # 로봇 위치 · 방향
    heading = th + body.bearing  # 물체 방향 (지도 기준)
    report = FireCreate(  # 보통 보고와 같은 모양으로
        robot_id=robot_id, confidence=body.confidence, kind=body.kind,  # 누가 · 얼마나 확실하게 · 무엇을
        position={"x": round(x + dist * math.cos(heading), 3), "y": round(y + dist * math.sin(heading), 3)},  # 물체 위치 추정
        view=Pose(x=round(x, 3), y=round(y, 3), theta=round(heading, 3)),  # 본 자리 + 물체를 바라보는 방향
    )  # 보고 끝
    return register_incident(report)[0]  # 등록 · 합치기


@app.post("/robots/{robot_id}/dispatch")  # POST /robots/pinky2/dispatch: 출동 (발견 지점을 모두 포인트로)
async def dispatch(robot_id: str):  # 가는 순서는 가까운 곳부터 반시계 (ros_bridge.pick_next_point)
    """아직 아무도 안 맡은 발견 지점(detected)을 모두 이 로봇의 포인트로 추가 → 가까운 곳부터 반시계로 찾아감"""  # docstring → Swagger 설명
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    battery_or_409(robot_id, bridge)  # 20단계: 배터리가 모자라면 시작 안 함
    if not (await nav2_up(ip, bridge)):  # Nav2 가 준비 안 됐으면
        raise HTTPException(status_code=409, detail="Nav2 가 꺼져 있어요. 위치 추정 칸에서 Nav2 를 먼저 켜세요.")  # 409
    if bridge.manual:  # 수동 조작 중이면
        raise HTTPException(status_code=409, detail="수동 조작이 켜져 있어요. 끄고 다시 눌러 주세요.")  # 409
    with FIRES_LOCK:  # 자물쇠
        todo = [f for f in FIRES if f.status == FireStatus.DETECTED and f.seen_count >= DISPATCH_MIN_SEEN]  # 맡을 지점들 (19단계: 한 번만 보인 건 빼고)
    if not todo:  # 없으면
        raise HTTPException(status_code=409, detail="출동할 발견 지점이 없어요.")  # 409
    lcd(robot_id, "dispatch")  # LCD: 출동
    if ACT_EFFECTS and not SIM:  # 21단계: 경찰차처럼 빨강/파랑 LED 를 번쩍이며 출발 (소리 없음, 20초)
        try:  # LED 가 안 돼도 출동은 계속
            await robot_shell.play_script(ip, "police")  # 경광등 시작 (기다리지 않음)
        except robot_shell.ShellError as ex:  # 연결 실패
            print(f"[출동] {robot_id} 경광등 실패: {ex}")  # 로그
    await asyncio.to_thread(voice.speak, "dispatch")  # 20단계: "출동합니다." (노트북 스피커, 말이 끝난 뒤 출발)
    points = [assign_incident(robot_id, f) for f in todo]  # 모두 포인트로
    return {"robot_id": robot_id, "points": points}  # 추가된 포인트들


@app.delete("/fires")  # DELETE /fires: 발견 지점 모두 지우기 (다시 시작할 때)
def clear_fires():  # 출동 로봇이 맡은 포인트도 같이 지움
    """발견 지점 모두 지우기 + 출동 로봇의 발견 지점 포인트도 지우고 멈춤"""  # docstring → Swagger 설명
    with FIRES_LOCK:  # 자물쇠
        FIRES.clear()  # 비우기
    for rid, robot in ROBOTS.items():  # 출동 로봇마다
        if robot.role == RobotRole.FIREFIGHTER:  # 출동 · 진화 로봇
            bridge_or_404(rid).clear_points()  # 포인트 비우기 + 정지
    sync_markers()  # 지도 갱신
    return {"fires": []}  # 결과


@app.delete("/fires/{fire_id}")  # DELETE /fires/3: 발견 지점 하나 지우기 (대시보드 선택 지우기)
def delete_fire(fire_id: int):  # 출동 로봇이 맡은 포인트도 같이 지움
    """발견 지점 하나 지우기 + 출동 로봇이 그 지점으로 가는 포인트도 지움 (가는 중이었으면 멈추고 다음 포인트로)"""  # docstring → Swagger 설명
    with FIRES_LOCK:  # 자물쇠
        fire = next((f for f in FIRES if f.id == fire_id), None)  # 찾기
        if fire is None:  # 없으면
            raise HTTPException(status_code=404, detail=f"{fire_id}번 발견 지점이 없어요.")  # 404
        FIRES.remove(fire)  # 지우기
    removed = 0  # 지운 포인트 수
    for rid, robot in ROBOTS.items():  # 출동 로봇마다
        if robot.role == RobotRole.FIREFIGHTER:  # 출동 · 진화 로봇
            removed += bridge_or_404(rid).remove_points({fire_id})  # 그 지점 포인트 지우기
    sync_markers()  # 지도 갱신
    return {"deleted": fire_id, "points_removed": removed}  # 결과


def detect_kinds(robot_id: str, expected: str | None) -> list[str]:  # 도착해서 카메라로 확인 → 조치할 종류들 (사람 먼저). 21단계: 서로 다른 장면 2장 이상에서 보인 것만, 가러 간 종류(expected)만, 다른 로봇이 있는 방향은 빼고
    seen = {k.value: 0 for k in IncidentKind}  # 종류마다 본 장면 수
    reached, last = False, None  # 감지 서버와 한 번이라도 통했는지, 마지막으로 센 장면의 시각
    bridge = bridge_or_404(robot_id)  # ROS 노드 (내 위치)
    end = time.monotonic() + CHECK_SECONDS  # 확인 마감
    while time.monotonic() < end:  # 마감까지
        try:  # 감지 서버가 꺼져 있을 수 있으니
            d = requests.get(f"{DETECTOR_URL}/robots/{robot_id}/detections", timeout=2).json()  # 최신 결과 (부르면 감지가 시작됨)
        except (requests.RequestException, ValueError):  # 연결 실패
            d = None  # 모름
        if d and d.get("running"):  # 감지가 돌고 있으면
            reached = True  # 통함
            if d.get("updated") != last and d.get("size"):  # 새 장면일 때만 셈 (같은 장면을 두 번 세면 한 번 잘못 본 것이 "두 번" 이 됨)
                last = d.get("updated")  # 기억
                pose, w = bridge.get_map_pose(), d["size"][0]  # 내 위치, 장면 폭
                labels = set()  # 이번 장면에서 인정한 이름표들
                for b in d.get("boxes", []):  # 박스마다
                    bearing = (0.5 - (b["box"][0] + b["box"][2]) / 2 / w) * d["hfov"]  # 화면 가운데 = 0, 왼쪽 +
                    if pose is None or other_robot_at(robot_id, pose, pose[2] + bearing) is None:  # 그 방향에 다른 로봇이 없을 때만 (로봇의 LED · LCD 를 불로 잘못 봄)
                        labels.add(b["label"])  # 인정
                seen["person"] += bool(labels & PERSON_LABELS)  # 요구조자 보임
                seen["fire"] += bool(labels & FIRE_LABELS)  # 화재 보임
            if seen.get(expected, 0) >= 2 or (expected is None and any(n >= 2 for n in seen.values())):  # 가러 간 것을 두 장면에서 봤으면 (손으로 찍은 포인트는 아무거나)
                break  # 충분
        time.sleep(0.3)  # 잠깐 쉬고 다시
    if not reached:  # 감지 서버를 못 쓰면 (꺼짐 · 카메라 없음)
        print(f"[출동] 감지 서버 확인 실패 → pinky1 이 본 종류({expected})로 진행")  # 로그
        return [expected] if expected else []  # pinky1 이 본 것을 믿음
    print(f"[출동] {robot_id} 확인: 요구조자 {seen['person']}장 · 화재 {seen['fire']}장 (가러 간 것: {expected})")  # 로그 (왜 조치했는지 · 안 했는지 나중에 볼 수 있게)
    return [k.value for k in SPEAK_ORDER if seen[k.value] >= 2 and expected in (None, k.value)]  # 두 장면 이상에서 본 것 중 가러 간 종류만 (사람 → 화재 순서)


def play_effect(robot_id: str, kind: str) -> float:  # 20단계: 조치 표시를 핑키에서 시작 (스레드에서 부름) → 표시 길이 [초] (못 켰으면 0)
    name, seconds = EFFECTS.get(kind, (None, 0.0))  # 스크립트 이름, 길이
    ip = ROBOT_IPS.get(robot_id)  # 로봇 IP
    if not ACT_EFFECTS or SIM or name is None or not ip:  # 안 쓰거나 시뮬레이션(핑키 터미널 없음)
        return 0.0  # 안 함
    try:  # 부저 · LED 는 없어도 임무는 계속
        asyncio.run_coroutine_threadsafe(robot_shell.play_script(ip, name), app.state.loop).result(timeout=10)  # 핑키 터미널은 서버 이벤트 루프에서만 쓸 수 있어서 거기에 맡기고 기다림
        return seconds  # 시작함
    except Exception as ex:  # 연결 실패 · 시간 초과
        print(f"[출동] {robot_id} 조치 표시({name}) 실패: {ex}")  # 로그
        return 0.0  # 표시 없이 진행


def act_on_arrival(robot_id: str, p: dict):  # 도착 조치: 확인 → 음성 → ACT_SECONDS 뒤 다음 (스레드에서 실행)
    fire = fire_by_id(p["ref"])  # 맡은 발견 지점 (손으로 찍은 포인트면 None)
    if fire is not None:  # 있으면
        with FIRES_LOCK:  # 자물쇠
            fire.status = FireStatus.EXTINGUISHING  # 조치 중
    kinds: list[str] = []  # 확인한 것
    try:  # 무슨 일이 있어도 아래 finally 에서 포인트를 끝내야 다음으로 감
        kinds = detect_kinds(robot_id, p["kind"])  # 카메라로 확인
        print(f"[출동] {robot_id} 포인트 {p['id']} 도착 → 확인: {kinds or '없음'}")  # 로그
        for k in kinds:  # 본 것마다
            t_end = time.monotonic() + play_effect(robot_id, k)  # 20단계: 로봇 사이렌 · LED 시작 (기다리지 않음) → 끝나는 시각
            lcd(robot_id, f"{'extinguish' if k == 'fire' else 'rescue'} {int(EFFECTS.get(k, ('', 6.0))[1]) + 4} dispatch")  # LCD: 진압 중 · 구조 중 (음성까지 끝날 만큼) → 다시 출동 화면
            voice.speak(k)  # 노트북 스피커로 안내 (끝날 때까지 기다림)
            time.sleep(max(0.0, t_end - time.monotonic()))  # 로봇 표시가 끝날 때까지 (다음 표시 · 이동과 겹치지 않게)
    finally:  # 끝나면
        if ACT_EFFECTS and not SIM and len([q for q in bridge_or_404(robot_id).get_points() if q["status"] == "waiting"]) > 0:  # 21단계: 갈 곳이 더 있으면 다시 경광등을 켜고 출발
            try:  # LED 가 안 돼도 계속
                asyncio.run_coroutine_threadsafe(robot_shell.play_script(ROBOT_IPS[robot_id], "police"), app.state.loop).result(timeout=10)  # 서버 이벤트 루프에 맡김 (이 함수는 스레드에서 돎)
            except Exception as ex:  # 연결 실패 · 시간 초과
                print(f"[출동] {robot_id} 경광등 실패: {ex}")  # 로그
        bridge_or_404(robot_id).finish_point(p["id"], ACT_SECONDS if kinds else 0.0, kinds)  # 조치했으면 ACT_SECONDS 뒤, 아무것도 없으면 바로 다음


def on_point_event(robot_id: str, p: dict, event: str):  # 출동 로봇의 포인트 일 알림 (ROS 스레드에서 불림 → 오래 걸리는 일은 스레드로)
    if event == "arrived":  # 도착
        threading.Thread(target=act_on_arrival, args=(robot_id, p), daemon=True).start()  # 확인 · 음성 (몇 초 걸림)
        return  # 끝
    if event == "done" or (event == "failed" and bridge_or_404(robot_id).nav_state == "aborted"):  # 19단계: 끝냈거나 못 가서 포기 (사용자가 취소한 건 빼고)
        threading.Timer(1.0, home_if_idle, args=(robot_id,)).start()  # 1초 뒤 (다음 포인트를 보냈는지 타이머가 먼저 정하게) 남은 게 없으면 홈으로
    fire = fire_by_id(p["ref"])  # 맡은 발견 지점
    if fire is None:  # 손으로 찍은 포인트 · 이미 지운 지점
        return  # 할 일 없음
    with FIRES_LOCK:  # 자물쇠
        if event == "done" and fire.kind.value in (p["result"] or []):  # 가서 그것을 확인하고 조치함
            fire.status = FireStatus.EXTINGUISHED  # 완료 (화재: 진화 완료 · 요구조자: 조치 완료)
        else:  # 못 감 · 가 보니 안 보임
            fire.status = FireStatus.FAILED  # 실패
    sync_markers()  # 지도 갱신


def home_if_idle(robot_id: str):  # 19단계: 포인트가 모두 끝났으면 홈으로 (출동 끝)
    bridge = bridge_or_404(robot_id)  # ROS 노드
    if AUTO_HOME and not bridge.busy():  # 남은 일이 없으면
        go_home(robot_id, bridge)  # 홈으로


# ----------------------------------------------------------------- 20단계: 준비 · 임무를 한 번에 (준비 → pinky1 순찰 → 홈 → pinky2 출동 → 홈)
MISSION: dict = {"running": False, "phase": "idle", "message": "", "log": [], "elapsed_s": 0}  # 임무 상태 (phase: idle · prepare · patrol · home1 · dispatch · home2 · done · stopped · error)
HOME_WAIT = 120.0  # [s] 홈에 도착하기를 기다리는 최대 시간
PREPARE_SCAN_WAIT = 15.0  # [s] 위치 추정을 켠 뒤 지도 · 라이다가 들어오기를 기다리는 최대 시간


def robot_by_role(role: RobotRole) -> str:  # 그 역할을 맡은 로봇 id (pinky1 = 탐사, pinky2 = 출동)
    return next(rid for rid, r in ROBOTS.items() if r.role == role)  # 첫 번째


async def prepare_robot(robot_id: str, home_here: bool = False) -> dict:  # 로봇 1대를 임무할 수 있는 상태로: bringup → 공유 지도로 위치 추정 → 라이다로 위치 잡기 → Nav2
    if SIM:  # 시뮬레이션: 핑키 터미널이 없어서 켜고 끄는 건 못 함 (sim/start_sim.sh 가 다 켜 둠)
        return {"robot_id": robot_id, "skipped": "시뮬레이션"}  # 건너뜀
    ip = robot_ip_or_409(robot_id)  # IP
    bridge = bridge_or_404(robot_id)  # ROS 노드
    battery_or_409(robot_id, bridge)  # 20단계: 배터리가 모자라면 시작 안 함
    name = shared_map_name()  # 공유 지도
    if name is None:  # 없으면
        raise HTTPException(status_code=409, detail="공유 지도가 없어요. 지도를 만들고 🗺 공유 지도로 쓰기를 누르세요.")  # 409
    if bridge.manual:  # 수동 조작 중이면 (위치를 잡는 동안 움직이면 안 됨)
        raise HTTPException(status_code=409, detail=f"{robot_id} 수동 조작이 켜져 있어요. 끄고 다시 눌러 주세요.")  # 409
    if not await shell_or_503(robot_shell.bringup_running(ip)):  # bringup 이 꺼져 있으면
        await bringup_start(robot_id)  # 켜기 (EKF · IMU · 초음파도 같이)
        await asyncio.sleep(5)  # 라이다 · 모터가 준비될 시간
    if await shell_or_503(robot_shell.slam_running(ip)):  # SLAM 이 켜져 있으면 (위치 추정과 같이 못 씀)
        await shell_or_503(robot_shell.slam_stop(ip))  # 끄기
    if not await shell_or_503(robot_shell.localization_running(ip)) or LOC_MAP_NAME.get(robot_id) != name:  # 위치 추정이 꺼져 있거나 다른 지도면
        if await shell_or_503(robot_shell.nav2_running(ip)):  # Nav2 가 켜져 있으면 (지도가 바뀌니 같이 다시)
            await shell_or_503(robot_shell.nav2_stop(ip))  # 끄기
        res = await localization_start(robot_id, MapLoad(name=name))  # 공유 지도로 위치 추정 켜기
        if not res["running"]:  # 안 켜졌으면
            raise HTTPException(status_code=502, detail=f"{robot_id} 위치 추정이 안 켜졌어요: {res['log'][-200:]}")  # 502
    found, t0 = None, time.monotonic()  # 라이다로 위치 찾기 (지도 · 스캔이 들어올 때까지 잠깐 기다림)
    while found is None and time.monotonic() - t0 < PREPARE_SCAN_WAIT:  # 시간 안에서
        found = await asyncio.to_thread(bridge.match_scan)  # 지도 전체에서 찾기
        if found is None:  # 아직 지도나 스캔이 없음
            await asyncio.sleep(1)  # 기다림
    pose = bridge.get_map_pose()  # 지금 추정 위치 (있으면)
    if found and pose:  # 추정 위치가 있으면 그 근처도 찾아봄
        near = await asyncio.to_thread(bridge.match_scan, pose[:2], 0.4)  # 반경 40 cm
        if near and near["score"] >= found["score"] - 0.03:  # 근처가 전체 최고와 비슷하게 맞으면
            found = near  # 근처를 믿음 (비슷하게 생긴 다른 곳으로 튀지 않게)
    if found is None or found["score"] < RELOC_MIN_SCORE:  # 못 찾았거나 잘 안 맞음
        raise HTTPException(status_code=422, detail=f"{robot_id} 위치를 못 잡았어요 (점수 {found['score'] if found else '없음'}). 📍 시작 위치를 직접 찍어 주세요.")  # 422
    bridge.set_initial_pose(found["x"], found["y"], found["theta"])  # AMCL 에 알려 줌
    res = await nav_start(robot_id)  # Nav2 켜기 (켜져 있으면 준비만 확인)
    if not res["ready"]:  # 준비 안 됨
        raise HTTPException(status_code=502, detail=f"{robot_id} Nav2 가 준비되지 않았어요: {res['log'][-200:]}")  # 502
    if home_here or robot_id not in HOMES:  # 임무 시작 (21단계: 로봇을 다른 자리에 놓고 시작해도 되게 — 예전 홈이 남아 있으면 다른 로봇이 서 있는 자리로 돌아가려다 막힘) · 홈이 없을 때
        set_home(robot_id, found["x"], found["y"], found["theta"])  # 지금 자리를 홈으로
    print(f"[준비] {robot_id} 완료: 지도 {name}, 위치 ({found['x']}, {found['y']}) 점수 {found['score']}")  # 로그
    return {"robot_id": robot_id, "map": name, "pose": found, "home": HOMES.get(robot_id)}  # 결과


@app.post("/robots/{robot_id}/prepare")  # POST /robots/pinky1/prepare: 임무 준비 (위치 추정 · 위치 잡기 · Nav2 를 한 번에)
async def prepare(robot_id: str):  # 30초쯤 걸림
    """bringup → 공유 지도로 위치 추정 → 라이다로 위치 잡기 → Nav2 를 한 번에. 로봇은 경기장 안에 멈춰 있어야 함"""  # docstring → Swagger 설명
    return await prepare_robot(robot_id)  # 결과


def mission_step(e: dict, phase: str, text: str):  # 임무 단계 바꾸기 + 기록
    e["phase"], e["message"] = phase, text  # 지금 단계
    e["log"].append(f"{datetime.now():%H:%M:%S} {text}")  # 기록 (대시보드에 표시)
    print(f"[임무] {text}")  # 로그


LOST_SECONDS = 20.0  # [s] 임무 중 로봇의 위치 · 라이다가 이만큼 안 오면 "연결 끊김" 으로 보고 임무 중단


def check_alive(e: dict):  # 21단계: 임무 중 두 로봇이 살아 있는지 (1초마다 부름) → 오래 끊기면 예외 (꺼진 로봇을 끝없이 기다리지 않게)
    for rid in ROBOTS:  # 로봇마다
        key = f"lost_{rid}"  # 끊긴 시각을 적어 둘 곳
        if SIM or bridge_or_404(rid).get_live()["alive"]:  # 살아 있으면 (3초 안에 위치나 라이다가 옴)
            e.pop(key, None)  # 기록 지움
        elif time.monotonic() - e.setdefault(key, time.monotonic()) > LOST_SECONDS:  # 끊긴 지 오래됐으면
            raise RuntimeError(f"{rid} 연결이 {LOST_SECONDS:.0f}초 넘게 끊겼어요 (전원 · Wi-Fi 확인)")  # 임무 중단


async def wait_home(robot_id: str, bridge) -> bool:  # 홈 도착 기다리기 → 도착했으면 True (홈이 없거나 못 가면 False)
    h, t0, bad = HOMES.get(robot_id), time.monotonic(), 0.0  # 홈, 시작 시각, "가는 중이 아님" 이 이어진 시간
    while h is not None and time.monotonic() - t0 < HOME_WAIT:  # 시간 안에서
        await asyncio.sleep(1)  # 1초마다
        st = bridge.nav_status()  # Nav2 상태
        if robot_id in HOMES and st["goal"] is None:  # 홈 목표를 아예 안 보냈으면 (홈에 다른 로봇이 서 있음 · Nav2 꺼짐)
            return False  # 기다리지 않음
        at_home = st["goal"] is not None and math.dist(st["goal"][:2], (h["x"], h["y"])) < 0.01  # 지금 목표가 홈인지
        if at_home and st["state"] == "succeeded":  # 도착
            return True  # 끝
        bad = 0.0 if st["state"] in ("sending", "active") else bad + 1.0  # 멈춰 있는 시간 (다시 보내기 3초를 기다려 줌)
        if bad > 15:  # 다시 보내지도 않고 멈춰 있으면
            return False  # 못 감
    return False  # 시간 초과


async def mission_loop(e: dict):  # 임무 본체 (백그라운드)
    t0 = time.monotonic()  # 시작 시각
    p1, p2 = robot_by_role(RobotRole.EXPLORER), robot_by_role(RobotRole.FIREFIGHTER)  # 탐사 로봇, 출동 로봇
    b1, b2 = bridge_or_404(p1), bridge_or_404(p2)  # ROS 노드들
    try:  # 끝나면 꼭 정리
        mission_step(e, "prepare", "두 로봇 준비 중 (위치 추정 · 위치 잡기 · Nav2)")  # 1) 준비
        await asyncio.gather(prepare_robot(p1, home_here=True), prepare_robot(p2, home_here=True))  # 둘 다 같이 (지금 서 있는 자리 = 각자의 홈)
        mission_step(e, "patrol", f"{p1} 순찰 시작")  # 2) 순찰
        await patrol_start(p1)  # 시작
        while PATROL[p1]["running"]:  # 끝날 때까지
            await asyncio.sleep(1)  # 1초마다
            check_alive(e)  # 로봇이 끊겼으면 중단
        if PATROL[p1]["phase"] != "done":  # 다 못 돌았으면 (멈춤 · 에러)
            raise RuntimeError(f"{p1} 순찰이 끝까지 못 갔어요: {PATROL[p1]['message']}")  # 중단
        mission_step(e, "home1", f"{p1} {PATROL[p1]['message']}")  # 3) 탐사 로봇 홈으로
        if not await wait_home(p1, b1):  # 못 돌아오면
            mission_step(e, "home1", f"⚠️ {p1} 가 홈에 못 돌아왔어요 (출동은 계속)")  # 알리고 계속
        with FIRES_LOCK:  # 자물쇠
            todo = [f for f in FIRES if f.status == FireStatus.DETECTED and f.seen_count >= DISPATCH_MIN_SEEN]  # 출동할 곳
        if not todo:  # 없으면
            mission_step(e, "done", "임무 끝: 발견한 곳이 없어서 출동하지 않았어요")  # 끝
            return  # 끝
        mission_step(e, "dispatch", f"{p2} 출동: {len(todo)}곳")  # 4) 출동
        await dispatch(p2)  # 발견 지점 → 포인트
        await asyncio.sleep(2)  # 포인트 타이머가 첫 목표를 보낼 시간
        while b2.busy():  # 포인트가 모두 끝날 때까지 (이동 · 확인 · 음성 · 조치)
            await asyncio.sleep(1)  # 1초마다
            check_alive(e)  # 로봇이 끊겼으면 중단
        mission_step(e, "home2", f"{p2} 조치 끝 → 홈으로")  # 5) 출동 로봇 홈으로
        await asyncio.sleep(2)  # 홈 목표가 나갈 시간 (home_if_idle 이 1초 뒤 보냄)
        back = await wait_home(p2, b2)  # 도착 기다림
        with FIRES_LOCK:  # 자물쇠
            ok = sum(f.status == FireStatus.EXTINGUISHED for f in FIRES)  # 조치 완료 수
        mission_step(e, "done", f"임무 끝: 조치 완료 {ok}/{len(todo)}곳" + ("" if back else f" (⚠️ {p2} 가 홈에 못 돌아왔어요)"))  # 끝
    except asyncio.CancelledError:  # POST /mission/stop
        mission_step(e, "stopped", "사용자가 임무를 멈췄어요")  # 표시
    except HTTPException as ex:  # 준비 · 시작 단계에서 거절됨
        mission_step(e, "error", f"임무 중단: {ex.detail}")  # 표시
    except Exception as ex:  # 그 밖의 문제
        mission_step(e, "error", f"임무 중단: {ex}")  # 표시
    finally:  # 어떻게 끝나든
        if e["phase"] in ("error", "stopped"):  # 중간에 끝났으면 남은 일을 지움 (로봇이 다시 연결됐을 때 혼자 움직이지 않게)
            if PATROL.get(p1, {}).get("running"):  # 순찰 중이면
                PATROL[p1]["task"].cancel()  # 멈춤
            b2.clear_points()  # 출동 포인트 지우기
        e["running"] = False  # 끝
        e["elapsed_s"] = round(time.monotonic() - t0)  # 걸린 시간


def mission_info() -> dict:  # 임무 상태 (task 는 빼고)
    out = {k: v for k, v in MISSION.items() if k not in ("task", "t0")}  # 복사
    if MISSION["running"]:  # 도는 중이면
        out["elapsed_s"] = round(time.monotonic() - MISSION["t0"])  # 지금까지 걸린 시간
    return out  # 결과


@app.get("/mission")  # GET /mission: 임무 진행 상황
def mission_status():  # 단계 · 기록
    """임무 진행: phase(idle · prepare · patrol · home1 · dispatch · home2 · done · stopped · error) 와 단계 기록"""  # docstring → Swagger 설명
    return mission_info()  # 상태


@app.post("/mission/start")  # POST /mission/start: 임무 시작 (준비 → 순찰 → 홈 → 출동 → 홈)
async def mission_start():  # 바로 돌아옴 (임무는 백그라운드), 진행은 GET /mission
    """두 로봇 준비 → 탐사 로봇 순찰 (발견하면 지도에 등록) → 홈 → 출동 로봇이 발견 지점을 돌며 조치 → 홈.
    두 로봇 모두 경기장 안에 멈춰 있어야 함 (바퀴가 움직여요)"""  # docstring → Swagger 설명
    if MISSION["running"]:  # 이미 하는 중
        raise HTTPException(status_code=409, detail="이미 임무 중이에요.")  # 409
    if any(d.get(rid, {}).get("running") for d in (EXPLORE, PATROL) for rid in ROBOTS):  # 탐색 · 순찰을 따로 돌리는 중이면
        raise HTTPException(status_code=409, detail="탐색 · 순찰 중이에요. 끝나거나 멈춘 뒤 눌러 주세요.")  # 409
    MISSION.update(running=True, phase="starting", message="", log=[], elapsed_s=0, t0=time.monotonic())  # 처음 상태
    MISSION["task"] = asyncio.create_task(mission_loop(MISSION))  # 백그라운드로 시작
    return mission_info()  # 상태


@app.post("/mission/stop")  # POST /mission/stop: 임무 멈춤 (두 로봇 모두 그 자리에 섬)
async def mission_stop():  # 순찰 · 출동 포인트도 같이 멈춤
    """임무 멈춤: 순찰을 멈추고 출동 포인트를 지움 (발견 지점은 남음)"""  # docstring → Swagger 설명
    if MISSION["running"]:  # 하는 중이면
        MISSION["task"].cancel()  # 취소
        try:  # 끝날 때까지
            await MISSION["task"]  # 기다림
        except asyncio.CancelledError:  # 취소 예외는 정상
            pass  # 무시
    for rid in ROBOTS:  # 로봇마다
        if PATROL.get(rid, {}).get("running"):  # 순찰 중이면
            await patrol_stop(rid)  # 멈춤
        bridge = bridge_or_404(rid)  # ROS 노드
        bridge.clear_points()  # 출동 포인트 지우기 (가는 중이면 멈춤)
        bridge.nav_cancel()  # 홈으로 가는 중이어도 멈춤
    return mission_info()  # 상태
