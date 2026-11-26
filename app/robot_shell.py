"""핑키 터미널 원격 실행: 핑키의 Jupyter(포트 8888) 터미널 API 로 명령을 보냄 (ssh 비밀번호 필요 없음).

1. GET  /lab                     → _xsrf 쿠키 받기 (Jupyter 보안 토큰)
2. POST /api/terminals           → 새 터미널 만들기 (bash, ~/.bashrc 적용 → ROS 환경 · 도메인 설정됨)
3. ws   /terminals/websocket/<n> → ["stdin", "명령\\r"] 보내고 ["stdout", "..."] 받기
4. DELETE /api/terminals/<n>     → 터미널 닫기
"""  # 모듈 설명 (docstring)

import asyncio  # 비동기 대기, 시간 제한
import base64  # 스크립트 파일 → 글자 (터미널로 보내기)
import gzip  # 큰 설정 파일 압축 (터미널 한 줄 길이 제한 때문)
import http.cookiejar  # 쿠키 저장 (_xsrf 토큰)
import json  # 터미널 메시지는 JSON 배열
import os  # 환경 변수 (PINKY_EKF)
import re  # 정규식: 터미널 색깔 코드 지우기
import time  # 상태 확인 결과를 기억한 시각
import urllib.request  # HTTP 요청 (표준 라이브러리)
from pathlib import Path  # 파일 경로 (핑키에 보낼 스크립트)

import websockets  # 웹소켓: 터미널 입출력 통로

ANSI = re.compile(r"\x1b\[[0-9;?]*[a-zA-Z]|\x1b\][^\x07]*\x07")  # 터미널 색깔 · 제목 코드 (출력에서 지울 것)
START = "__HOTPINKY_START__"  # 명령 출력이 시작된다는 표시
DONE = "__HOTPINKY_DONE__"  # 명령이 끝났다는 표시 (출력에서 이 글자가 나오면 끝)
BRINGUP = "ros2 launch pinky_bringup bringup_robot.launch.xml"  # 핑키 bringup 명령 (바퀴 · 라이다 · 배터리) — EKF 를 안 쓸 때
BRINGUP_EKF_FILE = Path(__file__).parent / "robot_files" / "bringup_ekf.launch.xml"  # EKF 용 bringup (바퀴 TF 만 끈 복사본 → odom TF 는 핑키 안의 EKF 가 보냄)
BRINGUP_EKF = "ros2 launch /tmp/hotpinky_bringup.launch.xml"  # 핑키에 복사한 위치로 실행
BRINGUP_PATTERN = r"ros2 launch (pinky_bringup bringup_robot|/tmp/hotpinky_bringup)\.launch\.xml"  # 켜짐 확인 · 끄기 때 찾는 글자 (둘 중 어느 쪽으로 켰든)
EKF = os.environ.get("PINKY_SIM") != "1" and os.environ.get("PINKY_EKF", "1") == "1"  # EKF 를 쓰는지 (실제 로봇이고 PINKY_EKF=0 이 아니면). EKF 는 핑키 안에서 실행 (아래 ekf_start)
BRINGUP_ARGS = "wheel_separation:=0.0953"  # 바퀴 간격 보정 (기본 0.0961 → 실측 9.5 cm · 회전 테스트로 0.0953, 2026-11-26 Docs/문제해결_1.html). 켤 때만 붙임 (pgrep 은 BRINGUP 으로 찾음)


class ShellError(Exception):  # 핑키 터미널 실행 실패 (main.py 에서 HTTP 에러로 바꿈)
    pass  # 내용 없음, 이름으로만 구분


def _open_terminal(ip: str):  # 새 터미널 만들기 → (opener, xsrf, 터미널 이름)
    jar = http.cookiejar.CookieJar()  # 쿠키 상자
    opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(jar))  # 쿠키를 자동으로 주고받는 요청기
    opener.open(f"http://{ip}:8888/lab", timeout=5).read()  # 첫 페이지를 열어 _xsrf 쿠키 받기
    xsrf = next((c.value for c in jar if c.name == "_xsrf"), "")  # 쿠키에서 토큰 꺼내기
    req = urllib.request.Request(f"http://{ip}:8888/api/terminals", method="POST", data=b"", headers={"X-XSRFToken": xsrf})  # 터미널 만들기 요청 (토큰 없으면 403)
    name = json.load(opener.open(req, timeout=5))["name"]  # 응답 {"name": "3"} 에서 터미널 이름
    return opener, xsrf, name  # 닫을 때도 필요해서 같이 반환


def _close_terminal(ip: str, opener, xsrf: str, name: str):  # 터미널 닫기 (안 닫으면 핑키에 계속 쌓임)
    req = urllib.request.Request(f"http://{ip}:8888/api/terminals/{name}", method="DELETE", headers={"X-XSRFToken": xsrf})  # 삭제 요청
    try:  # 이미 닫혔어도 괜찮음
        opener.open(req, timeout=5).read()  # 보내기
    except Exception:  # 실패해도
        pass  # 무시 (터미널이 남을 뿐 동작에는 문제 없음)


class _Terminal:  # 로봇 1대의 터미널 (열어 두고 재사용 → 명령마다 bash 를 새로 띄우지 않음, 문제해결_1 "명령 최적화")
    def __init__(self):  # 처음엔 안 열린 상태
        self.lock = asyncio.Lock()  # 한 번에 명령 1개씩 (같은 터미널에 두 명령이 섞이지 않게)
        self.ws = None  # 웹소켓 (None = 안 열림)
        self.opener = self.xsrf = self.name = None  # 닫을 때 필요한 것들
        self.seq = 0  # 명령 번호 (시작 · 끝 표시를 명령마다 다르게 → 지난 명령의 출력과 안 섞임)


_TERMS: dict[str, _Terminal] = {}  # 로봇 IP → 터미널


async def _term_open(ip: str, t: _Terminal):  # 터미널 열기 + 웹소켓 접속
    t.opener, t.xsrf, t.name = await asyncio.to_thread(_open_terminal, ip)  # 새 터미널 (HTTP 는 별도 스레드에서)
    t.ws = await websockets.connect(f"ws://{ip}:8888/terminals/websocket/{t.name}", open_timeout=5)  # 접속


async def _term_close(ip: str, t: _Terminal):  # 터미널 닫기 (안에서 돌던 명령도 같이 끝남, setsid 로 띄운 것은 그대로)
    ws, t.ws = t.ws, None  # 먼저 "안 열림" 으로
    if ws is not None:  # 웹소켓이 있으면
        try:  # 이미 끊겼어도 괜찮음
            await ws.close()  # 닫기
        except Exception:  # 실패해도
            pass  # 무시
    if t.name is not None:  # 터미널이 있으면
        await asyncio.to_thread(_close_terminal, ip, t.opener, t.xsrf, t.name)  # 핑키에서 지우기
        t.name = None  # 지움


async def _term_exec(t: _Terminal, cmd: str, timeout: float) -> str:  # 열린 터미널에서 명령 1개 실행 → 출력
    t.seq += 1  # 새 번호
    start, done = f"{START}{t.seq}", f"{DONE}{t.seq}"  # 이 명령만의 시작 · 끝 표시
    mark = lambda m: m[:5] + '""' + m[5:]  # 입력할 때는 __HOT""PINK_... 로 쪼개 씀 → 터미널이 입력 줄을 다시 보여 줘도 표시로 착각 안 함
    await t.ws.send(json.dumps(["stdin", f"echo {mark(start)}; ( {cmd} ); echo {mark(done)}\r"]))  # ( ) 안에서 실행 → cd · export 가 다음 명령에 안 남음
    out = []  # 받은 출력 조각들
    async with asyncio.timeout(timeout):  # timeout 초 안에 끝나야 함
        while True:  # 끝 표시가 나올 때까지
            msg = json.loads(await t.ws.recv())  # 메시지 1개 받기 ["stdout", "..."]
            if msg[0] == "stdout":  # 화면 출력이면
                out.append(msg[1])  # 모으기
                if done in ANSI.sub("", "".join(out)):  # 끝 표시가 출력되면 (입력 줄에는 쪼개져 있어서 안 나옴)
                    break  # 그만 받기
    text = ANSI.sub("", "".join(out))  # 전체 출력
    return text.split(start, 1)[-1].split(done, 1)[0].replace("\r", "").strip()  # 시작 표시 ~ 끝 표시 사이 = 명령의 실제 출력


async def run(ip: str, cmd: str, timeout: float = 15) -> str:  # 핑키에서 명령 1개 실행 → 출력 글자 (로봇마다 터미널 1개를 열어 두고 재사용)
    t = _TERMS.setdefault(ip, _Terminal())  # 이 로봇의 터미널
    async with t.lock:  # 다른 명령이 끝날 때까지 기다림 (차례대로)
        for attempt in (1, 2):  # 열어 둔 터미널이 끊겼으면 새로 열어서 한 번 더
            if t.ws is None:  # 안 열려 있으면
                try:  # 연결 실패 처리
                    await _term_open(ip, t)  # 열기
                except Exception as e:  # Jupyter 가 꺼져 있거나 IP 가 틀리면
                    await _term_close(ip, t)  # 반쯤 열린 것 정리
                    raise ShellError(f"핑키 Jupyter({ip}:8888) 에 연결할 수 없습니다: {e}") from e  # 안내
            try:  # 실행
                return await _term_exec(t, cmd, timeout)  # 결과
            except TimeoutError as e:  # 시간 초과 (명령이 아직 돌고 있을 수 있음)
                await _term_close(ip, t)  # 터미널째 닫아서 멈춤 → 다음 명령은 새 터미널
                raise ShellError(f"핑키 명령 시간 초과 ({timeout}초)") from e  # 안내
            except Exception as e:  # 웹소켓 끊김 등 (핑키 재부팅, Jupyter 재시작)
                await _term_close(ip, t)  # 정리
                if attempt == 2:  # 새로 열어도 안 되면
                    raise ShellError(f"핑키 터미널 오류: {e}") from e  # 안내


async def close_all():  # 서버가 꺼질 때: 열어 둔 터미널 모두 닫기 (안 닫으면 핑키에 bash 가 남음)
    for ip, t in list(_TERMS.items()):  # 로봇마다
        try:  # 꺼져 있는 로봇도 있으니
            await asyncio.wait_for(_term_close(ip, t), timeout=3)  # 닫기 (오래 걸리면 포기)
        except Exception:  # 실패해도
            pass  # 무시


STATUS_TTL = 2.0  # [s] 켜짐/꺼짐 확인 결과를 이 시간 동안 다시 씀 (짧은 시간에 여러 번 물어도 핑키에는 1번만)
_STATUS: dict[str, tuple[float, set]] = {}  # 로봇 IP → (확인한 시각, 켜져 있는 것 이름들)


def _status_patterns() -> dict[str, str]:  # 이름 → pgrep 으로 찾을 명령 글자 (아래 상수들이 정의된 뒤에 부름)
    return {"bringup": BRINGUP_PATTERN, "imu": IMU_TARGET, "ultrasonic": US_TARGET, "slam": SLAM, "nav2": NAV2, "localization": LOCALIZATION, "ekf": EKF_PATTERN, "camera": CAMERA, "lcd": LCD_TARGET}  # 확인할 것들


async def status(ip: str) -> set:  # 켜져 있는 것 이름들 {"bringup", "slam", ...} (pgrep 을 명령 1번에 모아서)
    hit = _STATUS.get(ip)  # 최근 결과
    if hit and time.monotonic() - hit[0] < STATUS_TTL:  # 아직 새것이면
        return hit[1]  # 그대로
    cmd = "; ".join(f'pgrep -f "{p}" >/dev/null && echo ON:{k}' for k, p in _status_patterns().items())  # 하나씩 확인해서 켜진 것만 출력
    out = await run(ip, cmd + "; true")  # 실행 (마지막 true: 끝 상태 코드 정리)
    on = {line[3:] for line in out.split() if line.startswith("ON:")}  # 켜진 것들
    _STATUS[ip] = (time.monotonic(), on)  # 기억
    return on  # 결과


def _status_changed(ip: str):  # 켜기 · 끄기 뒤: 기억한 결과 버림 (다음 확인은 핑키에 새로 물어봄)
    _STATUS.pop(ip, None)  # 지움


def _changes_status(fn):  # 데코레이터: 켜기 · 끄기 함수가 끝나면 (성공 · 실패 상관없이) 기억한 상태를 버림
    async def wrapper(ip: str, *args, **kwargs):  # 원래 함수 대신 불림
        try:  # 원래 함수 실행
            return await fn(ip, *args, **kwargs)  # 결과 그대로
        finally:  # 끝나면
            _status_changed(ip)  # 상태 다시 확인하게
    wrapper.__name__, wrapper.__doc__ = fn.__name__, fn.__doc__  # 이름 · 설명 유지
    return wrapper  # 바꾼 함수


async def bringup_running(ip: str) -> bool:  # 핑키에서 bringup 이 돌고 있는지
    return "bringup" in await status(ip)  # 모아서 확인한 결과에서


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def bringup_start(ip: str, wheel_separation: float | None = None, imu: bool = True, imu_yaw_scale: float = 1.0):  # bringup 켜기 (터미널을 닫아도 계속 돌게), wheel_separation: 로봇마다 보정한 바퀴 간격, imu: IMU 노드도 켤지 (robot_calib.json)
    cmd = BRINGUP  # 제조사 bringup (바퀴 TF 포함)
    if EKF:  # EKF 가 TF 를 보낼 때
        await push_file(ip, BRINGUP_EKF_FILE.read_bytes(), "/tmp/hotpinky_bringup.launch.xml")  # 바퀴 TF 만 끈 launch 복사
        cmd = BRINGUP_EKF  # 그걸로 실행
    args = f"wheel_separation:={wheel_separation}" if wheel_separation else BRINGUP_ARGS  # 로봇별 값 (없으면 기본)
    await run(ip, f"(setsid nohup {cmd} {args} > ~/hotpinky_bringup.log 2>&1 < /dev/null &)")  # ( ) 안에서 & → 터미널과 완전히 분리 (괄호 없이 '&;' 로 이어 쓰면 문법 오류), 출력은 로그 파일로
    starts = ([lambda ip: imu_start(ip, imu_yaw_scale)] if imu else []) + [us_start]  # 센서 노드들 (IMU 는 쓰는 로봇만 → 안 쓰면 CPU 절약)
    for start in starts:  # 하나씩
        try:  # 센서는 없어도 주행은 되니까 실패해도 bringup 은 그대로
            await start(ip)  # 켜기 (IMU: /imu_raw, 초음파: /ultrasonic)
        except ShellError:  # 복사 · 실행 실패
            pass  # 무시 (status 로 확인 가능)
    if EKF:  # EKF 를 쓰면
        await ekf_restart(ip, imu)  # 핑키 안의 EKF 도 새로 (바퀴 odom · IMU 방향이 0 부터 다시 시작 → EKF 도 새 기준으로)


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def bringup_stop(ip: str):  # bringup 끄기 (완전히 꺼질 때까지 기다림)
    nodes = "sllidar_node|joint_state_publisher|robot_state_publisher|pinky_bringup/bringup|battery_publisher"  # bringup 이 켜는 노드들
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{BRINGUP_PATTERN}"; '  # Ctrl+C 와 같은 신호 → launch 가 노드들을 정상 종료
        f'for i in $(seq 8); do pgrep -f "{BRINGUP_PATTERN}" >/dev/null || break; sleep 1; done; '  # 최대 8초 동안 꺼질 때까지 1초마다 확인 (joint_state_publisher 는 정상 종료가 안 돼서 보통 8초 뒤 강제 종료)
        f'pkill -9 -f "{BRINGUP_PATTERN}"; pkill -9 -f "{nodes}"; true'  # 그래도 남은 게 있으면 강제 종료 (-9), 없으면 아무 일 없음
    ), timeout=40)  # 넉넉한 시간 제한
    await ekf_stop(ip)  # EKF 도 같이 끄기 (bringup 없이 혼자 남으면 멈춘 위치를 계속 TF 로 보냄)
    await imu_stop(ip)  # IMU 노드도 같이 끄기
    await us_stop(ip)  # 초음파 노드도 같이 끄기


# ----------------------------------------------------------------- EKF (robot_localization): 핑키 안에서 실행
# 처음엔 PC 에서 돌렸는데, /odom 이 Wi-Fi 로 PC 에 왔다가 odom TF 가 다시 Wi-Fi 로 핑키에 돌아가느라 평균 0.1초 · 최대 0.8초 늦음
# → 도는 동안 AMCL · SLAM · Nav2 가 "조금 전 방향" 으로 라이다를 맞춰서 위치가 틀어짐. 핑키 안에서 돌리면 0.005초
EKF_PARAMS = Path(__file__).parent / "robot_files" / "ekf.yaml"  # EKF 설정 (PC 에 있는 파일)
EKF_NO_IMU = Path(__file__).parent / "robot_files" / "ekf_no_imu.yaml"  # IMU 를 안 쓰는 로봇용 덮어쓰기 (바퀴 회전 속도로 방향)
EKF_TARGET = "/tmp/hotpinky_ekf.yaml"  # 핑키에 복사할 위치
EKF_NO_IMU_TARGET = "/tmp/hotpinky_ekf_no_imu.yaml"  # 덮어쓰기 파일 위치
EKF_PATTERN = "__node:=hotpinky_ekf"  # pgrep · pkill 로 찾을 글자 (노드 이름 지정 인자)


async def ekf_running(ip: str) -> bool:  # 핑키에서 EKF 가 돌고 있는지
    return "ekf" in await status(ip)  # 모아서 확인한 결과에서


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def ekf_start(ip: str, imu: bool = True):  # EKF 켜기 (이미 켜져 있으면 그대로), imu=False 면 바퀴만
    if await ekf_running(ip):  # 켜져 있으면
        return  # 할 일 없음
    await push_file(ip, EKF_PARAMS.read_bytes(), EKF_TARGET)  # 설정 복사
    await push_file(ip, EKF_NO_IMU.read_bytes(), EKF_NO_IMU_TARGET)  # 덮어쓰기 파일도 (안 쓰더라도 복사해 둠)
    extra = "" if imu else f" --params-file {EKF_NO_IMU_TARGET}"  # IMU 를 안 쓰면 덮어쓰기 파일도 읽음
    await run(ip, (  # 터미널과 분리해서 실행, 출력은 로그 파일
        f"(setsid nohup ros2 run robot_localization ekf_node --ros-args --params-file {EKF_TARGET}{extra} "
        f"-r {EKF_PATTERN} > /tmp/hotpinky_ekf.log 2>&1 < /dev/null &)"
    ))  # run 끝


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def ekf_stop(ip: str):  # EKF 끄기 (꺼질 때까지 기다림)
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{EKF_PATTERN}"; '  # Ctrl+C 와 같은 신호
        f'for i in $(seq 10); do pgrep -f "{EKF_PATTERN}" >/dev/null || break; sleep 0.3; done; '  # 최대 3초 기다림
        f'pkill -9 -f "{EKF_PATTERN}"; true'  # 남았으면 강제 종료
    ))  # run 끝


async def ekf_restart(ip: str, imu: bool = True):  # EKF 다시 켜기 — bringup 을 다시 켰을 때 (위치 · 방향을 0 부터)
    await ekf_stop(ip)  # 끄고
    await ekf_start(ip, imu)  # 새로 켜기


# ----------------------------------------------------------------- IMU (BNO055): 리셋 없이 측정하는 우리 노드 (Docs/문제해결_1.html)
IMU_TARGET = "/tmp/hotpinky_imu_bno055.py"  # 핑키에 복사할 위치 (play_script 의 pkill 패턴 [a-z]+ 에 안 걸리는 이름: 숫자 포함)


async def imu_running(ip: str) -> bool:  # 핑키에서 IMU 노드가 돌고 있는지
    return "imu" in await status(ip)  # 모아서 확인한 결과에서


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def imu_start(ip: str, yaw_scale: float = 1.0):  # IMU 노드 켜기 (이미 켜져 있으면 그대로), yaw_scale: 로봇별 방향 배율 (robot_calib.json 의 imu_yaw_scale)
    if await imu_running(ip):  # 켜져 있으면
        return  # 할 일 없음
    await push_file(ip, (SCRIPTS / "imu_bno055.py").read_bytes(), IMU_TARGET)  # 최신 스크립트 복사
    await run(ip, (  # 명령 여러 개를 한 줄로
        "pkill -f pinky_imu_bno055/main_node; "  # 제조사 드라이버가 켜져 있으면 끄기 (리셋으로 칩을 멈추게 함, 같은 토픽 이름)
        f"(setsid nohup python3 {IMU_TARGET} --ros-args -p yaw_scale:={float(yaw_scale)} > /tmp/hotpinky_imu.log 2>&1 < /dev/null &)"  # 터미널과 분리해서 실행 (배율 전달), 출력은 로그 파일로
    ))  # run 끝


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def imu_stop(ip: str):  # IMU 노드 끄기
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{IMU_TARGET}"; '  # Ctrl+C 신호 → I2C 닫고 종료
        f'for i in $(seq 10); do pgrep -f "{IMU_TARGET}" >/dev/null || break; sleep 0.3; done; '  # 최대 3초 동안 꺼질 때까지 확인 (안 기다리면 바로 뒤 imu_start 가 "켜져 있음" 으로 착각)
        f'pkill -9 -f "{IMU_TARGET}"; true'  # 그래도 남았으면 강제 종료 (없어도 에러 아님)
    ))  # run 끝


# ----------------------------------------------------------------- 카메라 스트리머(:5000): 핑키를 다시 켜면 꺼져 있어서 서버가 켬
CAMERA = "/opt/pinky-camera/camera_server.py"  # 핑키에 깔려 있는 카메라 스트리머 (설정: /etc/pinky-camera/config.json, 블루투스로 정한 해상도 · fps)


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def camera_start(ip: str):  # 카메라 스트리머 켜기 (이미 켜져 있으면 그대로)
    await run(ip, f'pgrep -f "{CAMERA}" >/dev/null || (setsid nohup /usr/bin/python3 {CAMERA} >> /tmp/pinky-camera.log 2>&1 < /dev/null &)')  # 없을 때만 터미널과 분리해서 실행


# ----------------------------------------------------------------- LCD: 상황에 맞는 화면 (robot_scripts/lcd_show.py 가 핑키에서 계속 그림)
LCD_TARGET = "/tmp/hotpinky_lcd_show.py"  # 핑키에 복사할 위치 (밑줄이 있어서 play_script 의 pkill 패턴 [a-z]+ 에 안 걸림)
LCD_STATE = "/tmp/hotpinky_lcd_state"  # 지금 상황을 적는 파일 (lcd_show.py 가 읽음)


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def lcd_set(ip: str, state: str):  # LCD 화면 바꾸기: "search" (계속) 또는 "fire 4 search" (4초 보여 주고 search 로). 그리는 프로그램이 꺼져 있으면 켬
    if not re.fullmatch(r"[a-z]+( \d+(\.\d+)? [a-z]+)?", state):  # 정해진 모양만 (터미널 명령에 그대로 들어가므로)
        raise ShellError(f"LCD 상황 글자가 이상해요: {state}")  # 거절
    await run(ip, f"echo '{state}' > {LCD_STATE}")  # 상황 파일에 쓰기 (lcd_show.py 가 바로 읽음)
    if "lcd" not in await status(ip):  # 그리는 프로그램이 꺼져 있으면
        await push_file(ip, (SCRIPTS / "lcd_show.py").read_bytes(), LCD_TARGET)  # 최신 스크립트 복사
        await run(ip, f"(setsid nohup python3 {LCD_TARGET} > /tmp/hotpinky_lcd.log 2>&1 < /dev/null &)")  # 터미널과 분리해서 실행


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def lcd_stop(ip: str):  # LCD 그리기 끄기 (화면이 꺼짐)
    await run(ip, f'pkill -f "{LCD_TARGET}"; true')  # 스크립트가 멈추면서 화면을 지움


# ----------------------------------------------------------------- 초음파: 실제 핑키 bringup 엔 토픽이 없어서 우리 노드로 /ultrasonic (pinkylib.Ultrasonic)
US_TARGET = "/tmp/hotpinky_ultrasonic_ros.py"  # 핑키에 복사할 위치 (밑줄이 있어서 play_script 의 pkill 패턴 [a-z]+ 에 안 걸림)


async def us_running(ip: str) -> bool:  # 핑키에서 초음파 노드가 돌고 있는지
    return "ultrasonic" in await status(ip)  # 모아서 확인한 결과에서


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def us_start(ip: str):  # 초음파 노드 켜기 (이미 켜져 있으면 그대로)
    if await us_running(ip):  # 켜져 있으면
        return  # 할 일 없음
    await push_file(ip, (SCRIPTS / "ultrasonic_ros.py").read_bytes(), US_TARGET)  # 최신 스크립트 복사
    await run(ip, f"(setsid nohup python3 {US_TARGET} > /tmp/hotpinky_ultrasonic.log 2>&1 < /dev/null &)")  # 터미널과 분리해서 실행


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def us_stop(ip: str):  # 초음파 노드 끄기 (꺼질 때까지 기다림)
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{US_TARGET}"; '  # Ctrl+C 신호
        f'for i in $(seq 10); do pgrep -f "{US_TARGET}" >/dev/null || break; sleep 0.3; done; '  # 최대 3초 기다림
        f'pkill -9 -f "{US_TARGET}"; true'  # 남았으면 강제 종료
    ))  # run 끝


SCRIPTS = Path(__file__).parent / "robot_scripts"  # 핑키에서 실행할 스크립트 폴더


async def play_script(ip: str, name: str):  # robot_scripts/<name>.py 를 핑키에 복사해서 백그라운드로 실행 (부저 연주 등)
    code = base64.b64encode((SCRIPTS / f"{name}.py").read_bytes()).decode()  # 파일 → base64 글자 (따옴표 · 줄바꿈 걱정 없이 한 줄로 보냄)
    target = f"/tmp/hotpinky_{name}.py"  # 핑키에 저장할 위치
    await run(ip, (  # 명령 여러 개를 한 줄로
        'pkill -f "/tmp/hotpinky_[a-z]+\\.py"; sleep 0.3; '  # 이미 연주 중인 스크립트(캐논 · 사이렌) 가 있으면 멈춤 (부저 · LED 는 한 번에 하나만 쓸 수 있음)
        f"echo {code} | base64 -d > {target} && "  # 글자 → 파일로 복원
        f"(setsid nohup python3 {target} > /tmp/hotpinky_{name}.log 2>&1 < /dev/null &)"  # 터미널과 분리해서 실행 (연주가 끝날 때까지 기다리지 않음)
    ))  # run 끝


async def stop_scripts(ip: str):  # 실행 중인 스크립트(캐논 · 사이렌) 모두 멈추기
    await run(ip, 'pkill -f "/tmp/hotpinky_[a-z]+\\.py"; true')  # 없어도 에러 아님 (스크립트가 멈출 때 부저 · LED 를 끔)


# ----------------------------------------------------------------- 15단계: SLAM 지도 만들기 (slam_toolbox)
SLAM = "ros2 launch pinky_navigation map_building.launch.xml"  # 핑키에 깔린 SLAM 실행 명령 (slam_toolbox 만, Nav2 는 안 켬 → 메모리 절약)
SLAM_PARAMS = Path(__file__).parent / "robot_files" / "slam_params.yaml"  # 작은 경기장용 설정 (PC 에 있는 파일)


async def slam_running(ip: str) -> bool:  # 핑키에서 SLAM 이 돌고 있는지
    return "slam" in await status(ip)  # 모아서 확인한 결과에서


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def slam_start(ip: str):  # SLAM 켜기 (설정 파일을 핑키에 복사한 뒤 실행)
    code = base64.b64encode(SLAM_PARAMS.read_bytes()).decode()  # 설정 파일 → base64 글자 (한 줄로 보내려고)
    target = "/tmp/hotpinky_slam_params.yaml"  # 핑키에 저장할 위치
    await run(ip, (  # 명령 여러 개를 한 줄로
        f"echo {code} | base64 -d > {target} && "  # 글자 → 파일로 복원
        f"(setsid nohup {SLAM} slam_params_file:={target} > ~/hotpinky_slam.log 2>&1 < /dev/null &)"  # 우리 설정으로 SLAM 실행 (터미널과 분리, 출력은 로그 파일)
    ))  # run 끝


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def slam_stop(ip: str):  # SLAM 끄기 (완전히 꺼질 때까지 기다림)
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{SLAM}"; '  # Ctrl+C 와 같은 신호 → 정상 종료
        f'for i in $(seq 8); do pgrep -f "{SLAM}" >/dev/null || break; sleep 1; done; '  # 최대 8초 기다림
        f'pkill -9 -f "{SLAM}"; pkill -9 -f "sync_slam_toolbox_node"; true'  # 남은 게 있으면 강제 종료
    ), timeout=40)  # 넉넉한 시간 제한


# ----------------------------------------------------------------- 16단계: 자율 주행 (Nav2, SLAM 지도 위에서 길 찾기 + 주행)
NAV2 = "ros2 launch pinky_navigation navigation_launch.xml"  # 핑키에 깔린 Nav2 실행 명령 (지도 서버 · AMCL 없이 주행 노드만 → SLAM 지도를 그대로 사용)
NAV2_PARAMS = Path(__file__).parent / "robot_files" / "nav2_params.yaml"  # 작은 경기장용 설정 (PC 에 있는 파일)
NAV2_NODES = "controller_server|smoother_server|planner_server|behavior_server|bt_navigator|waypoint_follower|velocity_smoother|lifecycle_manager_navigation"  # Nav2 가 켜는 노드들 (lifecycle_manager_navigation 까지 정확히 → 위치 추정의 lifecycle_manager_localization 은 안 건드림)


async def nav2_running(ip: str) -> bool:  # 핑키에서 Nav2 가 돌고 있는지
    return "nav2" in await status(ip)  # 모아서 확인한 결과에서


async def push_file(ip: str, data: bytes, target: str):  # 큰 파일을 핑키에 복사 (터미널 한 줄은 최대 4096 글자라 나눠서 보냄)
    code = base64.b64encode(gzip.compress(data)).decode()  # 압축 → base64 글자 (15 KB 설정 → 약 7000 글자)
    chunks = [code[i:i + 3000] for i in range(0, len(code), 3000)]  # 3000 글자씩 자르기 (한 줄 제한보다 작게)
    await run(ip, f"rm -f {target}.b64")  # 예전 조각 지우기
    for c in chunks:  # 조각마다
        await run(ip, f"echo -n {c} >> {target}.b64")  # 이어 붙이기 (-n: 줄바꿈 없이)
    out = await run(ip, f"base64 -d {target}.b64 | gunzip > {target} && rm {target}.b64 && wc -c < {target}")  # 글자 → 압축 풀기 → 파일, 크기 출력
    if out.strip() != str(len(data)):  # 크기가 다르면 (조각이 빠짐)
        raise ShellError(f"파일 복사 실패: {target} ({out.strip()} / {len(data)} 바이트)")  # 안내


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def nav2_start(ip: str):  # Nav2 켜기 (설정 파일을 핑키에 복사한 뒤 실행)
    target = "/tmp/hotpinky_nav2_params.yaml"  # 핑키에 저장할 위치
    await push_file(ip, NAV2_PARAMS.read_bytes(), target)  # 설정 파일 복사 (15 KB 라 나눠서)
    await run(ip, f"(setsid nohup {NAV2} params_file:={target} use_sim_time:=false > ~/hotpinky_nav2.log 2>&1 < /dev/null &)")  # 우리 설정으로 Nav2 실행 (터미널과 분리, 출력은 로그 파일)


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def nav2_stop(ip: str):  # Nav2 끄기 (완전히 꺼질 때까지 기다림)
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{NAV2}"; '  # Ctrl+C 와 같은 신호 → 정상 종료
        f'for i in $(seq 8); do pgrep -f "{NAV2}" >/dev/null || break; sleep 1; done; '  # 최대 8초 기다림
        f'pkill -9 -f "{NAV2}"; pkill -9 -f "{NAV2_NODES}"; true'  # 남은 게 있으면 강제 종료
    ), timeout=40)  # 넉넉한 시간 제한


async def nav2_log(ip: str, lines: int = 20) -> str:  # Nav2 로그 끝부분 (켜지지 않을 때 원인 확인용)
    return await run(ip, f"tail -n {lines} ~/hotpinky_nav2.log 2>/dev/null")  # 마지막 몇 줄


# ----------------------------------------------------------------- 17단계: 위치 추정 (map_server + AMCL, 저장된 지도 위에서 로봇 위치 찾기)
LOCALIZATION = "ros2 launch pinky_navigation localization_launch.xml"  # 핑키에 깔린 위치 추정 실행 명령 (지도 서버 + AMCL)
LOC_NODES = "nav2_map_server/map_server|nav2_amcl/amcl|lifecycle_manager_localization"  # 위치 추정이 켜는 노드들 (끌 때 남은 것 정리용)
LOC_MAP = "/tmp/hotpinky_map"  # 핑키에 저장할 지도 파일 이름 (.pgm · .yaml)


async def localization_running(ip: str) -> bool:  # 핑키에서 위치 추정이 돌고 있는지
    return "localization" in await status(ip)  # 모아서 확인한 결과에서


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def localization_start(ip: str, yaml_path: Path):  # 위치 추정 켜기: PC 의 지도(pgm + yaml) 와 설정을 핑키에 복사한 뒤 실행
    import yaml  # YAML 읽기 · 쓰기 (PyYAML, 이 함수에서만 사용)
    conf = yaml.safe_load(yaml_path.read_text())  # 지도 설정: image, resolution, origin, 임계값
    pgm = (yaml_path.parent / conf["image"]).read_bytes()  # 지도 그림 (yaml 에 적힌 이름, yaml 과 같은 폴더 기준)
    conf["image"] = f"{LOC_MAP}.pgm"  # 핑키에서는 이 위치의 그림을 쓰도록 바꿈
    await push_file(ip, pgm, f"{LOC_MAP}.pgm")  # 그림 복사
    await push_file(ip, yaml.safe_dump(conf).encode(), f"{LOC_MAP}.yaml")  # 설정 복사
    await push_file(ip, NAV2_PARAMS.read_bytes(), "/tmp/hotpinky_nav2_params.yaml")  # AMCL 설정 (nav2_params.yaml 안의 amcl 칸, Nav2 와 같은 파일)
    await run(ip, (  # 터미널과 분리해서 실행, 출력은 로그 파일
        f"(setsid nohup {LOCALIZATION} map:={LOC_MAP}.yaml params_file:=/tmp/hotpinky_nav2_params.yaml use_sim_time:=false "
        f"> ~/hotpinky_localization.log 2>&1 < /dev/null &)"
    ))  # run 끝


@_changes_status  # 끝나면 켜짐/꺼짐 상태를 다시 확인하게
async def localization_stop(ip: str):  # 위치 추정 끄기 (완전히 꺼질 때까지 기다림)
    await run(ip, (  # 명령 여러 개를 한 줄로
        f'pkill -INT -f "{LOCALIZATION}"; '  # Ctrl+C 와 같은 신호 → 정상 종료
        f'for i in $(seq 8); do pgrep -f "{LOCALIZATION}" >/dev/null || break; sleep 1; done; '  # 최대 8초 기다림
        f'pkill -9 -f "{LOCALIZATION}"; pkill -9 -f "{LOC_NODES}"; true'  # 남은 게 있으면 강제 종료
    ), timeout=40)  # 넉넉한 시간 제한


async def localization_log(ip: str, lines: int = 20) -> str:  # 위치 추정 로그 끝부분 (켜지지 않을 때 원인 확인용)
    return await run(ip, f"tail -n {lines} ~/hotpinky_localization.log 2>/dev/null")  # 마지막 몇 줄
