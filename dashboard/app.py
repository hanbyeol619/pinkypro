import base64  # 그림 bytes → 글자(base64), HTML 안에 그림을 직접 넣을 때 사용
import math  # 라디안 → 도 (방향 표시)
import os  # 환경변수 읽기 (서버 주소)

import io  # bytes 를 파일처럼 (JPEG → PIL 그림)
import requests  # FastAPI 서버에 HTTP 요청 보내기
from pathlib import Path  # 파일 경로 (teleop.html 읽기)
import streamlit as st  # 웹 대시보드 화면 만들기
from PIL import Image  # 그림 열기 (Streamlit 이 이미 설치함)
from streamlit_image_coordinates import streamlit_image_coordinates  # 17단계: 그림을 클릭한 위치(픽셀) 받기

API_URL = os.environ.get("PINKY_API_URL", "http://127.0.0.1:8000")  # 서버 주소: 환경변수가 있으면 그 값, 없으면 내 PC 8000번
DETECTOR_URL = os.environ.get("PINKY_DETECTOR_URL", "http://127.0.0.1:8001")  # YOLO 감지 서버 주소 (detector/detector.py)

ROLE_KO = {"explorer": "🔍 탐사 · 화재 탐지", "firefighter": "🚒 출동 · 진화"}  # 역할 영문값 → 화면에 보여 줄 한글 + 아이콘
STATE_KO = {  # 로봇 상태 영문값 → 한글
    "idle": "대기", "exploring": "탐사 중", "navigating": "이동 중",  # 기본 상태들
    "extinguishing": "진화 중", "stopped": "정지", "error": "오류",  # 진화·정지·오류
}  # STATE_KO 끝
FIRE_KO = {  # 화재 진행 상태 → 아이콘 + 한글
    "detected": "🔥 발견", "assigned": "🚒 출동", "extinguishing": "💦 진화 중",  # 아직 꺼지지 않은 상태
    "extinguished": "✅ 진화 완료", "failed": "❌ 실패",  # 끝난 상태
}  # FIRE_KO 끝
ACTIVE = ("detected", "assigned", "extinguishing")  # 진행 중인(아직 꺼지지 않은) 화재 상태
KIND_KO = {"fire": "🔥 화재", "person": "🆘 요구조자"}  # 18단계: 발견 종류 → 화면 글자
PERSON_KO = {  # 18단계: 요구조자 지점의 진행 상태 (화재와 같은 값을 쓰지만 글자만 다르게)
    "detected": "🆘 발견", "assigned": "🚒 출동", "extinguishing": "🗣 조치 중",  # 진행 중
    "extinguished": "✅ 조치 완료", "failed": "❌ 실패",  # 끝
}  # PERSON_KO 끝


def status_ko(f: dict) -> str:  # 18단계: 지점 상태 글자 (종류에 맞게)
    table = PERSON_KO if f.get("kind") == "person" else FIRE_KO  # 종류별 표
    return table.get(f["status"], f["status"])  # 글자
ROBOT_IDS = ["pinky1", "pinky2"]  # 탭으로 보여 줄 로봇들

st.set_page_config(page_title="HotPinky-119 화재 대응 관제", page_icon="🚒", layout="wide")  # 브라우저 탭 제목·아이콘, 넓은 화면 (맨 처음 한 번만)
st.title("HotPinky-119 화재 대응 관제")  # 페이지 제목 (색·폰트는 .streamlit/config.toml 테마)
st.caption("🔍 pinky1 이 불을 찾으면 🚒 pinky2 가 출동해서 꺼요!")  # 제목 아래 한 줄 소개


def api_get(path: str, timeout: float = 2):  # GET 요청 공통 함수: 성공하면 JSON, 실패하면 화면에 에러 표시 후 None (timeout: 핑키 터미널을 거치는 API 는 길게)
    try:  # 요청 중 에러가 나도 대시보드가 죽지 않게
        r = requests.get(API_URL + path, timeout=timeout)  # 서버에 GET 요청 (기본 최대 2초 대기)
        r.raise_for_status()  # 404·500 같은 에러 응답이면 예외 발생
        return r.json()  # 응답 JSON → 파이썬 dict/list
    except requests.ConnectionError:  # 서버가 꺼져 있으면
        st.error(f"서버에 연결할 수 없습니다: {API_URL}")  # 짧은 안내만 표시
        return None  # 실패 표시
    except requests.RequestException as e:  # 그 밖의 요청 에러 (404, 타임아웃 등)
        st.error(f"API 오류 ({path}): {e}")  # 어떤 API 에서 무슨 에러인지 표시
        return None  # 실패 표시


def api_post(path: str, body: dict, timeout: float = 30):  # POST 요청 공통 함수: 성공하면 JSON, 실패하면 에러 표시 후 None
    try:  # 요청 중 에러가 나도 대시보드가 죽지 않게
        r = requests.post(API_URL + path, json=body, timeout=timeout)  # 블루투스 명령은 오래 걸려서 timeout 을 길게
    except requests.RequestException as e:  # 서버 연결 실패·시간 초과
        st.error(f"서버 요청 실패: {e}")  # 안내
        return None  # 실패 표시
    if r.status_code != 200:  # 503(블루투스 실패), 502(핑키 에러), 422(입력 오류) 등
        st.error(str(r.json().get("detail", r.text)))  # 서버가 알려 준 이유 표시
        return None  # 실패 표시
    return r.json()  # 성공: 핑키 응답


def wifi_panel():  # Wi-Fi 설정 1곳: 로봇을 골라 같은 Wi-Fi 로 연결
    with st.form("wifi_form"):  # 입력을 모았다가 버튼을 누를 때 한 번에 처리
        st.markdown("#### 📶 Wi-Fi 설정")  # 작은 제목
        targets = st.multiselect("연결할 로봇", ROBOT_IDS, default=ROBOT_IDS)  # 한 대 또는 두 대 선택
        c1, c2 = st.columns(2)  # Wi-Fi 이름 | 비밀번호
        ssid = c1.text_input("Wi-Fi 이름", value="fastcampus_13F")  # 연결할 Wi-Fi (PC 와 같은 것)
        psk = c2.text_input("Wi-Fi 비밀번호", type="password")  # 비밀번호 (화면에 ●●● 로 표시)
        if st.form_submit_button("📶 Wi-Fi 연결", type="primary"):  # 버튼을 누르면
            for rid in targets:  # 고른 로봇마다 차례로 (블루투스는 한 번에 한 대)
                address = st.session_state.get(f"{rid}_ble") or (api_get(f"/robots/{rid}/setup") or {}).get("address")  # 아래 카드에서 고른 기기 → 없으면 저장된 기기
                if not address:  # 어느 핑키인지 모르면
                    st.warning(f"{rid}: 아래 카드에서 블루투스 기기를 먼저 골라 주세요.")  # 안내
                    continue  # 다음 로봇
                with st.spinner(f"{rid} 가 Wi-Fi 에 연결하는 중... (최대 60초)"):  # 오래 걸림
                    evt = api_post(f"/robots/{rid}/setup/wifi", {"address": address, "ssid": ssid, "psk": psk or None}, timeout=75)  # 연결 요청
                if evt:  # 성공하면
                    st.success(f'{rid} 연결 성공 · IP {evt.get("ip")}')  # 새 IP 표시


def bringup_panel(robot_id: str):  # bringup(바퀴 · 라이다 · 배터리 노드) 상태 + 시작/정지 버튼
    try:  # 핑키가 꺼져 있을 수 있으니
        r = requests.get(f"{API_URL}/robots/{robot_id}/bringup", timeout=20)  # 서버가 핑키 터미널로 확인 (약 1초)
        running = r.json()["running"] if r.status_code == 200 else None  # True / False / 확인 불가(None)
    except requests.RequestException:  # 서버 연결 실패
        running = None  # 확인 불가
    label = {True: "🟢 실행 중", False: "⚪ 꺼짐"}.get(running, "❔ 확인 불가 (로봇 전원 · Wi-Fi 확인)")  # 상태 글자
    st.markdown(f"🚀 **bringup** {label}")  # 표시
    robot = api_get(f"/robots/{robot_id}") or {}  # 상태 카드 값 (배터리)
    battery = robot.get("battery")  # 배터리 [%], 모르면 None
    if battery is not None and battery < 25:  # 배터리가 25% 미만이면 (서버의 BATTERY_MIN 과 같게: 이보다 낮으면 탐색 · 순찰 · 출동 · 임무를 시작하지 않음)
        st.warning(f"🔋 배터리 {battery:.0f}% · 탐색 · 순찰 · 출동을 시작할 수 없어요. 충전 후 시작하세요.")  # 경고
    c1, c2 = st.columns(2)  # 시작 | 정지
    if c1.button("▶ 시작", key=f"{robot_id}_bringup_start", disabled=running is not False, width="stretch"):  # 꺼져 있을 때만 누를 수 있음
        with st.spinner("bringup 켜는 중... (라이다 · 모터 초기화)"):  # 기다리는 동안 표시
            if api_post(f"/robots/{robot_id}/bringup/start", {}, timeout=60):  # 켜기 요청
                st.rerun()  # 다시 그려서 상태 갱신
    if c2.button("■ 정지", key=f"{robot_id}_bringup_stop", disabled=running is not True, width="stretch"):  # 켜져 있을 때만 누를 수 있음
        with st.spinner("bringup 끄는 중..."):  # 기다리는 동안 표시
            if api_post(f"/robots/{robot_id}/bringup/stop", {}, timeout=60):  # 끄기 요청
                st.rerun()  # 다시 그려서 상태 갱신
    st.caption("시작하면 바퀴 모터도 켜져요. 로봇을 안전한 곳에 두세요.")  # 안전 안내


def setup_panel(robot_id: str, default_domain: int):  # 로봇 한 대의 블루투스 설정 카드 (Pinky Studio 기능)
    saved = api_get(f"/robots/{robot_id}/setup") or {}  # 마지막으로 읽은 설정 (없으면 빈 dict)
    devices = st.session_state.get("ble_devices", [])  # 위에서 검색한 핑키 목록
    with st.container(border=True):  # 테두리 상자
        st.markdown(f"#### 🤖 {robot_id}")  # 카드 제목
        names = {d["address"]: f'{d["name"]} ({d["rssi"]} dBm)' for d in devices}  # 주소 → 화면 이름 (신호 세기 포함)
        if saved.get("address") and saved["address"] not in names:  # 예전에 쓴 주소가 이번 검색에 없으면
            names[saved["address"]] = f'{saved["address"]} (저장됨)'  # 목록에 넣어 둠
        if not names:  # 고를 기기가 없으면
            st.info("위의 🔍 핑키 검색을 먼저 눌러 주세요.")  # 안내
            return  # 끝
        options = list(names)  # 주소 목록
        index = options.index(saved["address"]) if saved.get("address") in options else 0  # 저장된 기기가 있으면 그걸 기본 선택
        address = st.selectbox("블루투스 기기", options, index=index, format_func=names.get, key=f"{robot_id}_ble")  # 핑키 선택 (화면에는 이름 표시)

        st.markdown(  # 현재 설정 (metric 은 칸이 좁으면 IP 가 잘려서 글자로 전부 표시)
            f'📶 **Wi-Fi** `{saved.get("ssid", "—")}`  \n'  # 연결된 Wi-Fi (끝의 공백 2칸 + \n = 줄바꿈)
            f'🌐 **IP** `{saved.get("ip", "—")}`  \n'  # IP 주소 전체
            f'🔗 **도메인** `{saved.get("domain_id", "—")}`'  # ROS_DOMAIN_ID
        )  # markdown 끝
        bringup_panel(robot_id)  # bringup 상태 + 시작/정지 버튼
        if st.button("🔄 상태 읽기", key=f"{robot_id}_status", width="stretch"):  # 버튼을 누르면
            with st.spinner("블루투스로 읽는 중..."):  # 기다리는 동안 표시
                if api_post(f"/robots/{robot_id}/setup/status", {"address": address}):  # 성공하면
                    st.rerun()  # 다시 그려서 새 값 표시

        cam_on = saved.get("camera_on", False)  # 카메라 스트리머가 켜져 있는지
        label = "📷 카메라 끄기" if cam_on else "📷 카메라 켜기"  # 상태에 따라 버튼 이름
        if st.button(label, key=f"{robot_id}_camera", width="stretch"):  # 버튼을 누르면
            with st.spinner("카메라 설정 중..."):  # 기다리는 동안 표시
                if api_post(f"/robots/{robot_id}/setup/camera", {"address": address, "enabled": not cam_on}):  # 켜져 있으면 끄고, 꺼져 있으면 켬
                    st.rerun()  # 다시 그려서 버튼 이름 바꿈

        with st.form(f"{robot_id}_domain"):  # 도메인 설정 폼
            domain = st.number_input("ROS_DOMAIN_ID", 0, 232, value=int(saved.get("domain_id", default_domain)))  # 0~232
            if st.form_submit_button("🔗 도메인 적용", width="stretch"):  # 버튼을 누르면
                with st.spinner("설정하는 중..."):  # 기다리는 동안 표시
                    evt = api_post(f"/robots/{robot_id}/setup/domain", {"address": address, "domain_id": domain})  # 설정 요청
                if evt:  # 성공하면
                    st.success(f'ROS_DOMAIN_ID={evt.get("domain_id")} 적용 (핑키 새 터미널부터)')  # 안내


@st.fragment(run_every=3)  # 3초마다 이 부분만 다시 확인
def link_panel():  # 사이드바: 로봇마다 네트워크 · ROS 연결 상태
    for rid in ROBOT_IDS:  # pinky1, pinky2 차례로
        link = api_get(f"/robots/{rid}/link")  # 연결 상태 API 요청
        if link is None:  # 서버 에러면
            return  # 에러는 api_get 이 이미 표시함
        st.markdown(f"**🤖 {rid}** · 도메인 {link['domain_id']}")  # 로봇 이름 + 도메인 번호
        if link["network"] is None:  # IP 를 설정하지 않았으면
            st.caption(f"📶 IP 미설정 ({rid.upper()}_IP 환경변수)")  # 어떻게 설정하는지 안내
        elif link["network"]:  # ping 응답이 왔으면
            st.caption(f"📶 ✅ 네트워크 연결됨 · {link['ip']}")  # 성공
        else:  # 응답이 없으면
            st.caption(f"📶 ❌ 응답 없음 · {link['ip']}")  # 실패 (전원 · Wi-Fi 확인)
        if link["topics"] is None:  # 이 로봇용 ROS 노드가 없으면 (지금은 pinky2)
            st.caption("🔗 ROS 연결 준비 전")  # 안내
        else:  # 토픽 정보가 있으면
            for topic, n in link["topics"].items():  # 토픽마다
                st.caption(f"{'✅' if n else '❌'} {topic}")  # 발행자가 1개 이상이면 ✅, 0 이면 ❌
        camera = link.get("camera")  # 카메라 HTTP 확인 결과 (True / False / None)
        if camera is None:  # 카메라 주소를 모르면
            st.caption("📷 카메라 주소 없음 (블루투스로 카메라 켜기)")  # 안내
        else:  # 확인했으면
            st.caption(f"{'✅' if camera else '❌'} 📷 카메라 · {link['camera_url']}")  # 사진을 받았으면 ✅, 못 받았으면 ❌


@st.fragment(run_every=1)  # 1초마다 이 부분만 다시 그림 (영상은 <img> 가 계속 받으니 글자만 갱신)
def detection_info(robot_id: str):  # 지금 감지된 것 (화재 / Emergency / Normal + 신뢰도)
    try:  # 감지 서버가 꺼질 수 있으니
        d = requests.get(f"{DETECTOR_URL}/robots/{robot_id}/detections", timeout=2).json()  # 최신 결과
    except requests.RequestException:  # 연결 실패
        st.caption("감지 서버 응답 없음")  # 안내
        return  # 끝
    if not d["running"]:  # 아직 결과가 없으면
        st.caption(f'⏳ {d["error"] or "감지 준비 중"}')  # 이유
        return  # 끝

    def best(label):  # 그 이름표 중 가장 높은 신뢰도 (없으면 None)
        confs = [b["conf"] for b in d["boxes"] if b["label"] == label]  # 해당 박스들의 신뢰도
        return max(confs) if confs else None  # 최댓값

    fire, emergency, normal = best("fire"), best("Emergency"), sum(b["label"] == "Normal" for b in d["boxes"])  # 화재 · 요구조자 신뢰도, 서 있는 사람 수
    if fire is not None:  # 불이 보이면 (가장 먼저 알림)
        st.error(f"🔥 화재 감지! (신뢰도 {fire:.2f})")  # 빨간 경고
    if emergency is not None:  # 쓰러진 사람이 있으면
        st.error(f"🆘 요구조자 감지! (신뢰도 {emergency:.2f})")  # 빨간 경고
    elif normal:  # 서 있는 사람만 있으면
        st.success(f"🙂 Normal {normal}명")  # 초록 안내
    if fire is None and emergency is None and not normal:  # 아무것도 없으면
        st.caption("감지된 것 없음 (화재 · 사람)")  # 안내
    st.caption(f'YOLO {d["fps"]} fps')  # 처리 속도
    if d.get("auto_report"):  # 18단계: 자동 보고 중이면 마지막 보고 결과
        st.caption(f'📍 자동 보고: {d.get("report_note") or "아직 없음"}')  # 예: #2 fire (0.81, -0.32) · 5번 봄


CAM_STYLE = "width:100%; aspect-ratio:1/1; object-fit:contain; background:#2b1d24; border-radius:16px; display:block;"  # 카메라 · 라이다 · 지도 칸 공통: 칸 너비에 맞춘 정사각형


def camera_view(robot_id: str, detect: bool):  # 카메라 영상 칸 (detect: YOLO 박스 영상으로 볼지) → 아래 설명 글자를 돌려줌
    if detect:  # 요구조자 감지가 켜져 있으면
        try:  # 감지 서버가 켜져 있는지 먼저 확인
            requests.get(f"{DETECTOR_URL}/health", timeout=2).raise_for_status()  # 응답 확인
        except requests.RequestException:  # 꺼져 있으면
            detect = False  # 감지 영상 대신 일반 카메라 영상으로 (토글이 기본 On 이라 감지 서버가 꺼져 있어도 영상은 보이게)
        else:  # 켜져 있으면
            st.markdown(f'<img src="{DETECTOR_URL}/robots/{robot_id}/stream" style="{CAM_STYLE}">', unsafe_allow_html=True)  # 박스를 그린 영상 (브라우저가 감지 서버에서 직접 받음)
            return "🧠 YOLO 감지 영상"  # 설명
    note = "" if not st.session_state.get(f"{robot_id}_detect", True) else f" · ⚠️ 감지 서버 꺼짐 ({DETECTOR_URL})"  # 감지를 켰는데 서버가 꺼져서 일반 영상으로 보여 주는 경우 안내
    setup = api_get(f"/robots/{robot_id}/setup") or {}  # 블루투스로 읽은 설정 (실물 카메라 정보)
    if setup.get("camera_on") and setup.get("camera_url"):  # 실물 핑키 카메라 스트리머가 켜져 있으면
        st.markdown(f'<img src="{setup["camera_url"]}/stream" style="{CAM_STYLE}">', unsafe_allow_html=True)  # 브라우저가 핑키에서 MJPEG 을 직접 받음 (같은 Wi-Fi)
        return f'실물 카메라 · {setup["camera_url"]}{note}'  # 설명 (+ 감지 서버 꺼짐 안내)
    try:  # 서버가 꺼져 있을 수 있으니
        code = requests.get(f"{API_URL}/robots/{robot_id}/camera.jpg", timeout=2).status_code  # 사진 1장 API 로 ROS 카메라 상태 확인
    except requests.RequestException:  # 서버 연결 실패
        code = None  # 모름
    if code == 200:  # ROS 카메라 정상 (시뮬레이션)
        st.markdown(f'<img src="{API_URL}/robots/{robot_id}/camera" style="{CAM_STYLE}">', unsafe_allow_html=True)  # FastAPI 의 MJPEG
        return "ROS 카메라"  # 설명
    msg = {None: "서버에 연결할 수 없어요"}.get(code, "카메라가 꺼져 있어요 · 로봇 관제 탭에서 📷 카메라 켜기")  # 영상이 없을 때 안내
    st.markdown(  # 같은 크기의 빈 상자 + 가운데 안내 (라이다 · 지도 칸과 높이를 맞춤)
        f'<div style="{CAM_STYLE} display:flex; align-items:center; justify-content:center; color:#c9a9b8; font-size:0.9rem; text-align:center; padding:12px;">📷 {msg}</div>',  # 가운데 글자
        unsafe_allow_html=True,  # HTML 허용 (내가 쓴 HTML 만)
    )  # markdown 끝
    return ""  # 설명 없음


def report_toggle(robot_id: str):  # 18단계: 자동 발견 보고 On/Off (감지 서버에 저장된 값을 따름)
    try:  # 감지 서버가 꺼져 있을 수 있으니
        now_on = requests.get(f"{DETECTOR_URL}/robots/{robot_id}/detections", timeout=2).json().get("auto_report", False)  # 지금 값
    except (requests.RequestException, ValueError):  # 연결 실패
        return  # 스위치 없음
    want = st.toggle("📍 자동 보고", value=now_on, key=f"{robot_id}_report", help="화재 · 요구조자가 3장 연속 보이면 지도에 발견 지점으로 올려요")  # 스위치
    if want != now_on:  # 눌렀으면
        try:  # 바꾸기
            requests.post(f"{DETECTOR_URL}/robots/{robot_id}/report", json={"enabled": want}, timeout=2)  # 감지 서버에 저장
        except requests.RequestException as e:  # 실패
            st.error(f"자동 보고 설정 실패: {e}")  # 안내


def camera_card(robot_id: str):  # 카메라 칸: 제목 + 영상 + (요구조자 감지 토글 · 스크린샷 버튼) 한 줄
    st.markdown("#### 📷 카메라")  # 제목
    detect = st.session_state.get(f"{robot_id}_detect", True)  # 토글은 영상 아래에 있지만 값은 먼저 필요 (key 로 기억된 값, 처음엔 On)
    source = camera_view(robot_id, detect)  # 영상
    with st.container(horizontal=True, vertical_alignment="center"):  # 영상 아래 한 줄: 토글 | 버튼
        st.toggle("🧠 YOLO 감지 (화재 · 요구조자)", value=True, key=f"{robot_id}_detect")  # 기본 On: 켜면 YOLO 박스 영상으로 (감지 서버가 꺼져 있으면 일반 영상)
        if robot_id == "pinky1":  # 18단계: 탐사 로봇은 발견하면 자동으로 지도에 보고
            report_toggle(robot_id)  # 자동 보고 스위치
        if st.button("📸 스크린샷", key=f"{robot_id}_shot"):  # 지금 화면을 PC 에 저장
            shot = api_post(f"/robots/{robot_id}/screenshot", {})  # 서버가 찍어서 저장
            if shot:  # 성공하면
                st.toast(f'저장했어요 → {shot["path"]}', icon="📸")  # 잠깐 뜨는 알림 (칸 높이가 안 바뀜)
    if source.startswith("🧠"):  # 실제로 감지 영상을 보여 주는 중이면 (감지 서버가 꺼져서 일반 영상이면 결과 칸 없음)
        detection_info(robot_id)  # 감지 결과 (1초마다)
    elif source:  # 아니면
        st.caption(source)  # 영상 출처


@st.fragment(run_every=2)  # 이 함수 부분만 2초마다 다시 실행 (카메라 영상은 끊기지 않음)
def robot_card(robot_id: str, wide: bool = False):  # 로봇 상태 카드 (wide: 로봇 탭 맨 위처럼 한 줄로 길게)
    r = api_get(f"/robots/{robot_id}")  # 그 로봇 상태만 요청
    if r is None:  # 실패했으면
        return  # 에러는 api_get 이 이미 표시함
    link = "🟢 실시간 연결됨" if r["connected"] else "⚪ 로봇 신호 없음 (bringup 확인)"  # 위치 · 라이다가 3초 안에 왔는지
    p = r["pose"]  # 위치 dict (모르면 None)
    pose = f'{p["x"]:.2f}, {p["y"]:.2f}' if p else "—"  # 위치 글자 [m]
    heading = f'방향 {math.degrees(p["theta"]):.0f}°' if p else "위치 모름"  # 방향 [도]
    with st.container(border=True):  # 테두리 상자
        if wide:  # 한 줄 카드
            c0, c1, c2, c3 = st.columns([2, 1, 1, 1], vertical_alignment="center")  # 이름 | 상태 | 배터리 | 위치
            c0.markdown(f'#### 🤖 {r["id"]}')  # 이름
            c0.caption(f'{ROLE_KO.get(r["role"], r["role"])} · {link}')  # 역할 + 연결
        else:  # 세로 카드 (전체 탭)
            st.markdown(f'#### 🤖 {r["id"]}')  # 이름
            st.caption(f'{ROLE_KO.get(r["role"], r["role"])} · {link}')  # 역할 + 연결
            c1, c2, c3 = st.columns(3)  # 상태 | 배터리 | 위치
        c1.metric("상태", STATE_KO.get(r["state"], r["state"]))  # 상태(한글)
        c2.metric("배터리", f'{r["battery"]:.0f} %' if r["battery"] is not None else "—")  # 배터리, 모르면 —
        c3.metric("위치 (x, y) m", pose)  # odom 위치
        c3.caption(heading)  # 방향


@st.fragment(run_every=2)  # 2초마다 자동 갱신
def fire_panel(reporter: str | None = None, assignee: str | None = None, editable: bool = False):  # 화재 알림 + 목록 (reporter: 보고한 로봇, assignee: 출동 로봇으로 거르기, editable: 체크박스 + 지우기 버튼)
    fires = api_get("/fires")  # 화재 지점 목록 요청
    if fires is None:  # 실패했으면
        return  # 에러는 이미 표시됨
    if reporter is not None:  # 보고한 로봇으로 거르기 (pinky1 탭: 내가 찾은 불)
        fires = [f for f in fires if f["robot_id"] == reporter]  # 그 로봇이 보고한 것만
    if assignee is not None:  # 출동 로봇으로 거르기 (pinky2 탭: 내가 맡은 불)
        fires = [f for f in fires if f["assigned_robot"] == assignee]  # 그 로봇에 배정된 것만
    active = [f for f in fires if f["status"] in ACTIVE]  # 아직 꺼지지 않은 화재만 골라냄
    if active:  # 진행 중인 지점이 있으면
        n_fire = sum(f.get("kind", "fire") == "fire" for f in active)  # 화재 수
        st.error(f"🚨 진행 중 {len(active)}건 · 🔥 화재 {n_fire} · 🆘 요구조자 {len(active) - n_fire}")  # 빨간 경고 (위험 신호는 눈에 띄게 빨강 그대로)
    elif assignee is not None:  # 출동 로봇 탭인데 맡은 지점이 없으면
        st.success("맡은 곳이 없어요. 출동 대기 중 🌸")  # 대기 안내
    else:  # 그 밖에 진행 중인 지점이 없으면
        st.success("진행 중인 화재 · 요구조자가 없어요. 오늘도 평화로워요 🌸")  # 초록 안내
    if not fires:  # 기록이 하나도 없으면
        if editable:  # 지우기 버튼 칸이면
            delete_buttons([], assignee or reporter or "all")  # 버튼은 보이게 (모두 지우기는 다른 탭의 발견 지점도 지움)
        return  # 표는 그리지 않음
    rows = []  # 표에 넣을 행 목록
    for f in reversed(fires):  # 최신 화재가 위로 오도록 거꾸로
        rows.append({  # 화재 지점 하나 = 표 한 행
            "번호": f["id"],  # 지점 번호
            "종류": KIND_KO.get(f.get("kind"), "🔥 화재"),  # 18단계: 화재 · 요구조자
            "상태": status_ko(f),  # 아이콘 + 한글 상태
            "위치 (x, y)": f'({f["position"]["x"]:.2f}, {f["position"]["y"]:.2f})',  # map 좌표 [m]
            "신뢰도": f'{f["confidence"]:.2f}',  # 가장 높은 탐지 신뢰도
            "본 횟수": f["seen_count"],  # 같은 불을 몇 번 봤는지
            "출동 로봇": f["assigned_robot"] or "—",  # 배정된 로봇, 없으면 — (None or "—" → "—")
            "발견": f["created_at"][11:19],  # 처음 발견한 시각 (HH:MM:SS 부분만)
            "마지막 확인": f["last_seen"][11:19],  # 마지막으로 본 시각
        })  # 행 끝
    if not editable:  # 보기만 하는 표
        st.dataframe(rows, hide_index=True, width="stretch")  # 표로 표시 (왼쪽 행 번호 숨김, 가로 꽉 채움)
        return  # 끝
    event = st.dataframe(  # 19단계: 행마다 맨 앞(번호 왼쪽)에 체크박스가 붙는 표 (따로 칸을 만들지 않음)
        rows, hide_index=True, width="stretch", key=f"fires_table_{assignee or reporter or 'all'}",  # 표 (key: 다시 그려도 체크 유지)
        on_select="rerun", selection_mode="multi-row",  # 체크하면 다시 그려서 선택된 행을 알려 줌 (여러 개 가능)
    )  # 표 끝
    delete_buttons([rows[i]["번호"] for i in event.selection.rows], assignee or reporter or "all")  # 체크한 행의 번호들로 버튼


def delete_buttons(selected: list[int], where: str = "all"):  # 19단계: 🗑 선택 지우기 · 🧹 모두 지우기 버튼 한 줄 (where: 어느 탭인지 → 버튼 key 가 겹치지 않게)
    with st.container(horizontal=True):  # 한 줄
        if st.button(f"🗑 선택 지우기 ({len(selected)})", key=f"fires_delete_selected_{where}", disabled=not selected, help="체크한 항목만 지워요. pinky2 가 그곳으로 가는 중이면 멈추고 다음 지점으로 가요"):  # 선택 지우기
            ok = [i for i in selected if api_delete(f"/fires/{i}") is not None]  # 하나씩 지우기 (DELETE /fires/{id})
            if ok:  # 지운 게 있으면
                st.toast(f"🗑 {len(ok)}개 지웠어요: " + ", ".join(f"#{i}" for i in ok), icon="🗑")  # 알림
                st.rerun()  # 표 다시 그리기 (체크 상태도 초기화)
        if st.button("🧹 모두 지우기", key=f"fires_delete_all_{where}", help="발견한 화재 · 요구조자를 모두 지우고 pinky2 포인트도 비운 뒤 멈춰요 (pinky1 이 찾고 아직 출동 안 한 것도 지워요)"):  # 모두 지우기
            if api_delete("/fires") is not None:  # 비우기 (DELETE /fires: 발견 지점 + 출동 로봇 포인트 + 정지)
                st.toast("🧹 발견한 화재 · 요구조자를 모두 지웠어요", icon="🧹")  # 알림
                st.rerun()  # 표 다시 그리기


@st.fragment(run_every=1)  # 1초마다 이 부분만 다시 그림 (라이다 그림 갱신)
def lidar_view(robot_id: str):  # 라이다 스캔 그림 (위에서 본 모습)
    box = CAM_STYLE  # 카메라 칸과 같은 정사각형 (갱신해도 안 흔들림)
    try:  # 서버가 꺼져 있을 수 있으니
        r = requests.get(f"{API_URL}/robots/{robot_id}/lidar.jpg", timeout=2)  # 서버가 그린 라이다 그림 요청
        code = r.status_code  # 응답 코드
    except requests.RequestException:  # 서버 연결 실패
        code = None  # 코드 없음
    if code == 200:  # 정상
        data = base64.b64encode(r.content).decode()  # JPEG bytes → base64 글자
        st.markdown(f'<img src="data:image/jpeg;base64,{data}" style="{box}">', unsafe_allow_html=True)  # 그림을 HTML 에 직접 넣음 (따로 내려받지 않아서 높이가 0 이 되는 순간이 없음)
        st.caption("▲ = 로봇 (위쪽이 앞) · 원 20 cm 간격, 최대 1 m")  # 읽는 법
        return  # 끝
    msg = {  # 그림이 없을 때 상자 안에 보여 줄 안내
        None: "서버에 연결할 수 없어요",  # 서버 꺼짐
        404: f"{robot_id} 라이다는 아직 연결되지 않았어요",  # ROS 연결 전
    }.get(code, f"{robot_id} 라이다 신호가 없어요 · 로봇 bringup 확인")  # 그 밖(503): 스캔이 안 들어옴
    st.markdown(  # 같은 크기의 빈 상자 + 가운데 안내 (그림이 있다 없다 해도 칸 크기가 그대로)
        f'<div style="{box} display:flex; align-items:center; justify-content:center; color:#c9a9b8; font-size:0.9rem; text-align:center; padding:12px;">📡 {msg}</div>',  # 가운데 정렬 글자
        unsafe_allow_html=True,  # HTML 허용 (내가 쓴 HTML 만)
    )  # markdown 끝
    st.caption("▲ = 로봇 (위쪽이 앞) · 원 20 cm 간격, 최대 1 m")  # 아래 설명 자리도 유지 (높이 맞춤)


MAP_PX = 480  # 지도 그림 한 변 픽셀 (map.jpg?size= 와 클릭 좌표 변환에 같은 값을 써야 함)
HEADINGS = {"→": 0, "↗": 45, "↑": 90, "↖": 135, "←": 180, "↙": -135, "↓": -90, "↘": -45}  # 지도 그림 기준 방향 → 각도 [도] (지도 x 방향 = 오른쪽 = 0°, 위 = 90°)


def on_map_click(robot_id: str, click: dict):  # 17단계: 지도를 클릭했을 때 (지금 모드에 맞게 처리)
    u = click["x"] * MAP_PX / click["width"]  # 화면에 보인 크기 → map.jpg 픽셀 (칸 너비에 맞춰 늘어나 있어서)
    v = click["y"] * MAP_PX / click["height"]  # 세로도 같게
    xy = api_get(f"/robots/{robot_id}/map/xy?u={u:.1f}&v={v:.1f}&size={MAP_PX}")  # 서버가 지도 좌표 [m] 로 바꿔 줌 (지도 밖이면 에러 표시)
    if xy is None:  # 지도 밖 · 서버 에러
        return  # 그대로 (모드 유지 → 다시 클릭)
    mode = st.session_state.get(f"{robot_id}_map_mode")  # 지금 모드
    if mode == "init":  # 📍 시작 위치 찍기
        heading = HEADINGS[st.session_state.get(f"{robot_id}_heading") or "↑"]  # 고른 방향 (선택 해제 상태면 ↑)
        body = {"x": xy["x"], "y": xy["y"], "theta": math.radians(heading)}  # 위치 + 방향 [rad]
        if api_post(f"/robots/{robot_id}/initial_pose", body):  # AMCL 에 보내기
            st.toast(f'📍 시작 위치: ({xy["x"]:.2f}, {xy["y"]:.2f}) m · {heading}°', icon="📍")  # 잠깐 뜨는 알림
            st.session_state[f"{robot_id}_map_mode"] = None  # 한 번 찍으면 모드 끝
    elif mode == "point":  # 🎯 포인트 찍기 (모드 유지 → 여러 개 연달아 찍기)
        res = api_post(f"/robots/{robot_id}/points", {"x": xy["x"], "y": xy["y"]})  # 서버 목록에 추가 → 차례가 되면 찾아감
        if res:  # 성공
            p = res["point"]  # 추가된 포인트
            st.toast(f'🎯 포인트 {p["id"]}: ({p["x"]:.2f}, {p["y"]:.2f}) m', icon="🎯")  # 알림


def api_delete(path: str):  # DELETE 요청 공통 함수: 성공하면 JSON, 실패하면 에러 표시 후 None
    try:  # 서버가 꺼져 있을 수 있으니
        r = requests.delete(API_URL + path, timeout=5)  # 요청
        r.raise_for_status()  # 에러 응답이면 예외
        return r.json()  # 성공
    except requests.RequestException as e:  # 실패
        st.error(f"API 오류 ({path}): {e}")  # 안내
        return None  # 실패 표시


POINT_KO = {"waiting": "⏳ 대기", "going": "🟡 이동 중", "acting": "🗣 조치 중", "done": "✅ 도착", "failed": "❌ 실패"}  # 포인트 상태 → 화면 글자
POINT_KIND = {"fire": "🔥", "person": "🆘"}  # 18단계: 포인트 종류 아이콘 (손으로 찍은 포인트는 없음)


@st.fragment(run_every=1)  # 1초마다 지도 그림만 다시 그림 (SLAM 이 1초마다 지도를 갱신)
def map_view(robot_id: str):  # SLAM 지도 그림 (라이다 그림과 같은 정사각형 칸)
    box = CAM_STYLE  # 카메라 칸과 같은 정사각형 (갱신해도 안 흔들림)
    try:  # 서버가 꺼져 있을 수 있으니
        r = requests.get(f"{API_URL}/robots/{robot_id}/map.jpg?size={MAP_PX}", timeout=2)  # 서버가 그린 지도
    except requests.RequestException:  # 연결 실패
        r = None  # 없음
    mode = st.session_state.get(f"{robot_id}_map_mode")  # 17단계: 클릭 모드 (None = 보기만, "init" = 시작 위치 찍기, "point" = 포인트 찍기)
    if r is not None and r.status_code == 200 and mode:  # 지도가 있고 클릭 모드면
        click = streamlit_image_coordinates(  # 클릭할 수 있는 그림 (누른 위치를 돌려줌)
            Image.open(io.BytesIO(r.content)), width="stretch", key=f"{robot_id}_map_click",  # 칸 너비에 맞춤, key 로 마지막 클릭 기억
            image_format="JPEG", cursor="crosshair",  # JPEG 으로 보내서 가볍게, 마우스는 십자 모양
        )  # 컴포넌트 끝
        last = st.session_state.get(f"{robot_id}_last_click")  # 이미 처리한 클릭의 시각
        if click and click.get("unix_time") != last:  # 새로 누른 클릭이면 (1초마다 다시 그려도 같은 클릭을 두 번 처리하지 않게)
            st.session_state[f"{robot_id}_last_click"] = click.get("unix_time")  # 처리했다고 기억
            on_map_click(robot_id, click)  # 모드에 맞게 처리
    elif r is not None and r.status_code == 200:  # 지도가 있으면 (보기만)
        data = base64.b64encode(r.content).decode()  # JPEG → base64 글자
        st.markdown(f'<img src="data:image/jpeg;base64,{data}" style="{box}">', unsafe_allow_html=True)  # 그림을 HTML 에 직접 넣음 (깜빡임 없음)
    else:  # 아직 지도가 없으면
        st.markdown(  # 같은 크기의 빈 상자 + 안내
            f'<div style="{box} display:flex; align-items:center; justify-content:center; color:#c9a9b8; font-size:0.9rem; text-align:center; padding:12px;">🗺 SLAM 을 시작하면 지도가 그려져요</div>',  # 가운데 글자
            unsafe_allow_html=True,  # HTML 허용 (내가 쓴 HTML 만)
        )  # markdown 끝
    st.caption("벽 = 핑크 · 빈 곳 = 흰색 · ▲ = 로봇 · + = 원점 · 하늘색 점 = 탐색할 곳 · 노란 × = 목표 · 번호 동그라미 = 포인트 · 주황 ◆ = 화재 · 빨강 ⊕ = 요구조자 (회색 = 끝남)")  # 읽는 법
    if robot_id != "pinky2":  # 17단계 포인트 기능은 일단 pinky2 만
        return  # 버튼 없음
    with st.container(horizontal=True, vertical_alignment="center"):  # 17단계: 지도 아래 한 줄: 모드 버튼들
        set_mode = lambda m: st.session_state.__setitem__(f"{robot_id}_map_mode", m)  # 모드 바꾸기 (버튼 on_click 에서 → 다시 그리기 전에 실행돼서 rerun 이 필요 없음)
        if mode:  # 찍는 중이면 (시작 위치 · 포인트)
            st.button("✔ 그만 찍기" if mode == "point" else "✖ 취소", key=f"{robot_id}_mode_off", on_click=set_mode, args=(None,))  # 보기 모드로 돌아가기
        else:  # 보기 모드면 버튼들
            st.button("📍 시작 위치", key=f"{robot_id}_init_btn", on_click=set_mode, args=("init",), help="로봇이 지금 지도의 어디에 있는지 클릭해서 알려 줘요 (위치 추정 모드)")  # 시작 위치 찍기 모드
            st.button("🎯 포인트", key=f"{robot_id}_point_btn", on_click=set_mode, args=("point",), help="누르고 지도를 클릭하면 포인트가 찍히고, 가까운 곳부터 반시계로 찾아가요")  # 포인트 찍기 모드
            if st.button("🚒 출동", key=f"{robot_id}_dispatch", type="primary", help="pinky1 이 찾은 화재 · 요구조자를 모두 포인트로 → 가까운 곳부터 반시계로 찾아가서 안내 음성 후 30초 조치"):  # 18단계: 출동
                res = api_post(f"/robots/{robot_id}/dispatch", {})  # 발견 지점 → 포인트
                if res:  # 성공
                    st.toast(f'🚒 출동! {len(res["points"])}곳', icon="🚒")  # 알림
        if st.button("🧹 모두 지우기", key=f"{robot_id}_points_clear", help="찍은 포인트를 모두 지우고, 가는 중이면 멈춰요"):  # 언제나 누를 수 있음 (가는 중에도 멈추게)
            if api_delete(f"/robots/{robot_id}/points") is not None:  # 비우기 + 취소
                st.toast("🧹 포인트를 모두 지웠어요", icon="🧹")  # 알림
    if mode == "init":  # 시작 위치 모드 안내 + 방향 고르기
        st.segmented_control("로봇 방향 (지도 그림 기준)", list(HEADINGS), default="↑", key=f"{robot_id}_heading")  # 로봇 앞이 지도 그림에서 어느 쪽을 보는지
        st.info("방향(화살표)을 고른 뒤, 로봇이 있는 곳을 지도에서 클릭하세요")  # 무엇을 해야 하는지
    elif mode == "point":  # 포인트 모드 안내
        st.info("지도를 클릭할 때마다 포인트가 찍혀요 · 가까운 곳부터 반시계로 찾아가요")  # 무엇을 해야 하는지
    try:  # 서버가 꺼져 있을 수 있으니
        pts = requests.get(f"{API_URL}/robots/{robot_id}/points", timeout=2).json()  # 포인트 목록 + Nav2 상태
    except (requests.RequestException, ValueError):  # 연결 실패 · JSON 아님
        pts = None  # 모름
    if pts and pts["points"]:  # 찍은 포인트가 있으면
        st.caption(" · ".join(f'{p["id"]}{POINT_KIND.get(p.get("kind"), "")} {POINT_KO.get(p["status"], p["status"])}' for p in pts["points"]))  # 예: 1🔥 ✅ 도착 · 2🆘 🟡 이동 중 · 3 ⏳ 대기
        acting = next((p for p in pts["points"] if p["status"] == "acting"), None)  # 18단계: 조치 중인 포인트
        if acting:  # 있으면
            left = acting.get("act_left")  # 남은 초 (음성이 끝나야 정해짐)
            st.caption(f'포인트 {acting["id"]} 조치 중 · ' + (f"{left}초 뒤 다음 포인트" if left is not None else "카메라 확인 · 안내 음성 중"))  # 진행 상황
        going = next((p for p in pts["points"] if p["status"] == "going"), None)  # 가는 중인 포인트
        if going and pts["nav"]["distance_remaining"] is not None:  # 남은 거리를 알면
            st.caption(f'포인트 {going["id"]} 까지 {pts["nav"]["distance_remaining"] * 100:.0f} cm')  # 진행 상황
        if any(p["status"] == "waiting" for p in pts["points"]) and not pts["nav_ready"]:  # 대기 중인데 Nav2 가 꺼져 있으면
            st.warning("Nav2 가 꺼져 있어서 기다리는 중이에요")  # 안내


def localization_panel(robot_id: str):  # 17단계: 저장된 지도로 위치 추정 시작 / 정지 (SLAM 대신)
    st.markdown("#### 📌 저장된 지도로 위치 찾기")  # 작은 제목
    info = api_get(f"/robots/{robot_id}/localization", timeout=15)  # 지금 상태 (핑키 터미널로 확인, 약 1초 → 넉넉하게)
    if info is None:  # 서버 · 로봇 에러
        return  # 에러는 api_get 이 표시함
    maps = [m["name"] for m in (api_get("/maps") or [])]  # data/maps 의 지도 이름들
    if info["running"]:  # 켜져 있으면
        st.success(f'🟢 위치 추정 중 · {info["map"] or "?"}')  # 상태
        nav = api_get(f"/robots/{robot_id}/nav", timeout=15) or {}  # Nav2 상태 (포인트로 찾아가려면 필요, 핑키 터미널을 거쳐서 넉넉하게)
        with st.container(horizontal=True):  # 버튼 한 줄
            if nav.get("ready"):  # Nav2 준비됨
                if st.button("⏹ Nav2 끄기", key=f"{robot_id}_nav_stop"):  # 끄기
                    with st.spinner("Nav2 끄는 중..."):  # 기다리는 동안
                        api_post(f"/robots/{robot_id}/nav/stop", {}, timeout=60)  # 목표 취소 + 끄기
                    st.rerun()  # 상태 다시 그리기
            elif st.button("▶ Nav2 켜기", key=f"{robot_id}_nav_start", type="primary"):  # 켜기 (포인트를 찾아가는 주행 노드)
                with st.spinner("Nav2 켜는 중... (약 15초)"):  # 기다리는 동안
                    res = api_post(f"/robots/{robot_id}/nav/start", {}, timeout=90)  # 켜기
                if res and not res["ready"]:  # 켜졌는데 준비가 안 됐으면
                    st.code(res.get("log", ""))  # 로그
                st.rerun()  # 상태 다시 그리기
            if st.button("⏹ 위치 추정 끄기", key=f"{robot_id}_loc_stop"):  # 끄기
                with st.spinner("끄는 중..."):  # 기다리는 동안
                    api_post(f"/robots/{robot_id}/localization/stop", {}, timeout=60)  # 목표 취소 + 끄기
                st.rerun()  # 상태 다시 그리기
        st.caption("🟢 Nav2 준비됨 → 지도의 🎯 포인트 로 찍으면 찾아가요" if nav.get("ready") else "Nav2 를 켜야 포인트로 찾아가요")  # 안내
    else:  # 꺼져 있으면
        shared = (api_get("/maps/shared") or {}).get("name") or st.session_state.get("shared_map", "pinky_map_edited")  # 공유 지도 (서버에 저장, 🗺 공유 지도로 쓰기) → 없으면 다른 로봇이 쓰던 지도
        default = maps.index(shared) if shared in maps else 0  # 있으면 기본으로
        name = st.selectbox("지도", maps, index=default, key=f"{robot_id}_loc_map")  # 지도 고르기
        if st.button("▶ 위치 추정 시작", key=f"{robot_id}_loc_start", type="primary", disabled=not maps):  # 시작
            with st.spinner("지도를 핑키에 보내고 AMCL 켜는 중... (약 20초)"):  # 기다리는 동안
                res = api_post(f"/robots/{robot_id}/localization/start", {"name": name}, timeout=120)  # 복사 + 실행
            if res and res["running"]:  # 켜졌으면
                st.session_state["shared_map"] = name  # 19단계: 다른 로봇 칸에서도 이 지도가 기본으로 골라짐
                if (api_get("/maps/shared") or {}).get("name") is None:  # 공유 지도가 아직 없으면
                    api_post("/maps/shared", {"name": name})  # 이 지도를 공유 지도로
                st.success("켜졌어요 → 지도 아래 📍 시작 위치 로 로봇 위치를 알려 주세요")  # 다음 할 일
            elif res:  # 안 켜졌으면
                st.error("위치 추정이 안 켜졌어요")  # 실패
                st.code(res.get("log", ""))  # 로그 끝부분
    st.caption("SLAM 과 같이 못 켜요 · pinky1 · pinky2 가 같은 지도를 쓰면 발견 지점 좌표를 그대로 공유해요")  # 주의


def slam_panel(robot_id: str):  # SLAM 지도 만들기: 시작/정지 + 실시간 지도 + 저장
    st.markdown("#### 🧭 지도 만들기 (SLAM)")  # 작은 제목
    try:  # 핑키가 꺼져 있을 수 있으니
        r = requests.get(f"{API_URL}/robots/{robot_id}/slam", timeout=20)  # 서버가 핑키 터미널로 확인 (약 1초)
        info = r.json() if r.status_code == 200 else {}  # 상태
    except requests.RequestException:  # 연결 실패
        info = {}  # 모름
    running = info.get("running")  # True / False / 모름(None)
    label = {True: "🟢 실행 중", False: "⚪ 꺼짐"}.get(running, "❔ 확인 불가 (로봇 전원 · Wi-Fi 확인)")  # 상태 글자
    st.markdown(f"**SLAM** {label}")  # 표시
    reset = st.checkbox("지금 자리를 원점으로", key=f"{robot_id}_slam_reset", help="bringup 을 다시 켜서 odom 을 0 부터 다시 셉니다 (약 15초). 끄면 bringup 을 켰던 자리가 원점이에요.")  # 원점 옵션
    c1, c2 = st.columns(2)  # 시작 | 정지
    if c1.button("▶ 시작", key=f"{robot_id}_slam_start", disabled=running is not False, width="stretch"):  # 꺼져 있을 때만
        with st.spinner("SLAM 켜는 중..." + (" (bringup 다시 켜는 중)" if reset else "")):  # 기다리는 동안 표시
            if api_post(f"/robots/{robot_id}/slam/start?reset_origin={str(reset).lower()}", {}, timeout=90):  # 켜기 요청
                st.rerun()  # 상태 갱신
    if c2.button("■ 정지", key=f"{robot_id}_slam_stop", disabled=running is not True, width="stretch"):  # 켜져 있을 때만
        with st.spinner("SLAM 끄는 중..."):  # 기다리는 동안 표시
            if api_post(f"/robots/{robot_id}/slam/stop", {}, timeout=60):  # 끄기 요청
                st.rerun()  # 상태 갱신
    m = info.get("map")  # 지도 크기
    if m:  # 지도가 있으면
        st.caption(f'크기 {m["size_m"][0]} × {m["size_m"][1]} m · 한 칸 {m["resolution"] * 100:.0f} cm')  # 정보
    with st.form(f"{robot_id}_map_save", border=False):  # 저장 폼 (이름 입력 + 버튼)
        n1, n2 = st.columns([2, 1])  # 이름 | 덮어쓰기
        name = n1.text_input("지도 이름", value="arena", key=f"{robot_id}_map_name")  # 파일 이름
        overwrite = n2.checkbox("덮어쓰기", key=f"{robot_id}_map_overwrite")  # 같은 이름이면 덮어쓸지
        if st.form_submit_button("💾 지도 저장", width="stretch"):  # 누르면
            saved = api_post(f"/robots/{robot_id}/map/save", {"name": name, "overwrite": overwrite})  # 서버가 data/maps 에 저장
            if saved:  # 성공
                st.success(f'저장했어요 → {saved["yaml"]}')  # 위치 안내
    maps = api_get("/maps") or []  # 저장된 지도 목록
    if maps:  # 하나라도 있으면
        l1, l2 = st.columns([2, 1], vertical_alignment="bottom")  # 선택 | 버튼 (버튼을 선택 상자 높이에 맞춤)
        pick = l1.selectbox("저장된 지도", [m["name"] for m in maps], key=f"{robot_id}_map_pick")  # 고르기
        if l2.button("📂 불러오기", key=f"{robot_id}_map_load", disabled=running is True, width="stretch"):  # SLAM 중엔 덮어써지니 막기
            if api_post(f"/robots/{robot_id}/map/load", {"name": pick}):  # 서버가 읽어서 지도 교체
                st.success(f"'{pick}' 지도를 불러왔어요")  # 안내
    st.caption("수동 조작으로 경기장을 천천히 한 바퀴 돌며 지도를 채워요. 정지해도 마지막 지도는 저장돼요.")  # 사용법


TELEOP_HTML = (Path(__file__).parent / "teleop.html").read_text()  # 조작 패드 HTML (자리 표시 __API__ 등을 바꿔서 사용)


def teleop_panel(robot_id: str):  # 수동 조작: On/Off 스위치 + 속도 + 방향 패드
    st.markdown("#### 🎮 수동 조작")  # 작은 제목
    state = api_get(f"/robots/{robot_id}/manual")  # 서버의 현재 On/Off
    if state is None:  # 서버 에러면
        return  # 에러는 api_get 이 이미 표시함
    on = st.toggle("수동 조작 On", value=state["enabled"], key=f"{robot_id}_manual")  # 스위치 (처음 값 = 서버 상태)
    if on != state["enabled"]:  # 스위치를 바꿨으면
        api_post(f"/robots/{robot_id}/manual", {"enabled": on})  # 서버에 알림 (Off 면 즉시 정지)
    c1, c2 = st.columns(2)  # 직진 속도 | 회전 속도
    lin = c1.slider("직진 속도 [m/s]", 0.05, 0.20, 0.10, 0.01, key=f"{robot_id}_lin")  # 기본 0.1 m/s (서버 최대 0.2)
    ang = c2.slider("회전 속도 [rad/s]", 0.3, 1.5, 0.8, 0.1, key=f"{robot_id}_ang")  # 기본 0.8 rad/s (서버 최대 1.5)
    html = (TELEOP_HTML  # 자리 표시를 실제 값으로 바꿈
            .replace("__API__", API_URL).replace("__ROBOT__", robot_id)  # 서버 주소, 로봇
            .replace("__LIN__", str(lin)).replace("__ANG__", str(ang))  # 속도
            .replace("__ENABLED__", "true" if on else "false").replace("__CLS__", "" if on else "off"))  # On/Off
    st.iframe(html, height=240)  # 조작 패드 (HTML 문자열을 iframe 으로, JS 실행 · 대시보드 문서 접근 가능 → 키보드를 화면 어디서든 받음)
    if on:  # On 이면
        st.caption("⚠️ 바퀴가 실제로 움직여요. 키를 떼거나 0.5초 동안 명령이 없으면 자동으로 멈춰요.")  # 안전 안내
    home_buttons(robot_id)  # 19단계: 🏠 홈으로 돌아가기 · 📌 지금 위치를 홈으로


def home_buttons(robot_id: str):  # 19단계: 홈(출발 위치) 버튼 한 줄 + 지금 홈 좌표
    info = api_get(f"/robots/{robot_id}/home") or {}  # 홈 (없으면 None)
    home = info.get("home")  # {"x", "y", "theta"}
    with st.container(horizontal=True):  # 버튼 한 줄
        if st.button("🏠 홈으로 돌아가기", key=f"{robot_id}_home_go", type="primary", disabled=home is None, help="Nav2 로 홈(출발 위치)까지 가요"):  # 홈으로
            if api_post(f"/robots/{robot_id}/home/go", {}, timeout=30):  # 보내기
                st.toast(f"🏠 {robot_id} 홈으로 돌아가요", icon="🏠")  # 알림
        if st.button("📌 지금 위치를 홈으로", key=f"{robot_id}_home_set", help="로봇이 지금 있는 곳을 홈으로 기억해요 (📍 시작 위치를 찍어도 홈이 돼요)"):  # 홈 정하기
            res = api_post(f"/robots/{robot_id}/home", {})  # 지금 위치
            if res:  # 성공
                st.toast(f'📌 홈: ({res["home"]["x"]:.2f}, {res["home"]["y"]:.2f})', icon="📌")  # 알림
                st.rerun()  # 좌표 다시 표시
        if st.button("🧭 위치 다시 잡기", key=f"{robot_id}_reloc", help="지금 라이다 스캔을 지도와 맞춰서 로봇 위치를 다시 찾아요 (멈춰 있을 때 · 위치 추정이 켜져 있을 때). 위치가 틀어졌거나 로봇을 손으로 옮겼을 때 눌러요. 홈은 안 바뀌어요"):  # 라이다로 위치 찾기
            res = api_post(f"/robots/{robot_id}/relocalize", {}, timeout=30)  # 찾기 (몇 초)
            if res:  # 성공
                st.toast(f'🧭 위치: ({res["x"]:.2f}, {res["y"]:.2f}) · 맞는 정도 {res["score"]:.2f}', icon="🧭")  # 알림
    if home:  # 홈이 있으면
        st.caption(f'🏠 홈 ({home["x"]:.2f}, {home["y"]:.2f}) · 지도에 초록 집 · 할 일이 끝나면 자동으로 돌아와요')  # 안내
    else:  # 없으면
        st.caption("🏠 홈이 아직 없어요 → 📍 시작 위치를 찍거나 📌 를 누르세요")  # 안내


def buzzer_panel(robot_id: str):  # 부저: 핑키 스피커로 연주
    st.markdown("#### 🔔 부저")  # 작은 제목
    c1, c2, c3 = st.columns([2, 2, 1])  # 캐논 | 사이렌 | 멈춤
    if c1.button("🎵 캐논 연주", key=f"{robot_id}_canon", width="stretch"):  # 버튼을 누르면
        with st.spinner("핑키에 연주 보내는 중..."):  # 기다리는 동안 표시
            if api_post(f"/robots/{robot_id}/buzzer/canon", {}):  # 연주 시작 요청 (서버는 시작만 하고 바로 응답)
                st.success("🎵 파헬벨 캐논 연주 중 (약 30초)")  # 안내
    if c2.button("🚨 사이렌", key=f"{robot_id}_siren", width="stretch"):  # 버튼을 누르면
        with st.spinner("핑키에 사이렌 보내는 중..."):  # 기다리는 동안 표시
            if api_post(f"/robots/{robot_id}/buzzer/siren", {}):  # 사이렌 시작 요청
                st.success("🚨 사이렌 · LED 빨강/파랑 (약 10초)")  # 안내
    if c3.button("■", key=f"{robot_id}_buzzer_stop", width="stretch", help="연주 · 사이렌 멈춤 (LED 끔)"):  # 멈춤
        api_post(f"/robots/{robot_id}/buzzer/stop", {})  # 멈춤 요청
    st.caption("🎵 파헬벨 캐논 약 30초 · 🚨 사이렌 + LED 빨강/파랑 약 10초 · ■ 멈춤")  # 버튼 설명


EXPLORE_PHASE = {  # 탐색 단계 → 화면 글자
    "idle": "⚪ 대기", "starting": "🟡 준비 중 (SLAM · Nav2 켜는 중)", "spin": "🟡 제자리 한 바퀴",  # 시작 전 · 준비
    "moving": "🟢 탐색 중", "waiting": "🟡 실패한 곳 다시 시도 대기", "done": "✅ 탐색 완료", "timeout": "⏱ 시간 제한으로 멈춤",  # 진행 · 끝
    "stopped": "⏹ 멈춤", "error": "❌ 오류",  # 멈춤 · 오류
}  # 끝


@st.fragment(run_every=2)  # 2초마다 이 칸만 다시 그림 (진행 상황 갱신)
def clean_candidate(robot_id: str, e: dict):  # 탐색이 끝난 지도: 원본 | 다듬은 후보 나란히 + 점수 + 공유 지도로 쓰기 버튼
    if e.get("cleaning"):  # 다듬는 중
        st.info("🧹 지도 다듬는 중... (똑바로 세우기 → 벽 직선으로)")  # 안내
        return  # 다음에 다시 그림
    c = e.get("clean")  # 결과
    if not c:  # 아직 없음 (예전 탐색)
        return  # 표시 안 함
    if c.get("error"):  # 실패
        st.warning(f'🧹 자동 다듬기 실패: {c["error"]}')  # 이유
        return  # 끝
    cols = st.columns(2)  # 원본 | 후보
    for col, name, label in ((cols[0], e["saved_map"], "원본 (SLAM)"), (cols[1], c["clean_map"], "다듬은 후보")):  # 둘 다
        try:  # 그림 받기
            r = requests.get(f"{API_URL}/maps/{name}/image", timeout=3)  # PNG
            if r.status_code == 200:  # 있으면
                col.image(r.content, caption=f"{label} · {name}", width="stretch")  # 표시
        except requests.RequestException:  # 실패
            col.caption(f"{label}: 그림을 못 받았어요")  # 안내
    score = f'벽 일치 {c["wall_match"] * 100:.0f}%'  # 원본 ↔ 다듬은 벽
    if "shared_match" in c:  # 공유 지도와 비교했으면
        score += f' · 공유 지도({c["shared"]})와 일치 {c["shared_match"] * 100:.0f}%'  # 원본 ↔ 공유 지도
    (st.success if c.get("verdict") == "좋음" else st.warning)(f'{"✅" if c.get("verdict") == "좋음" else "⚠️"} {c.get("verdict")} · {score}')  # 판정
    shared = (api_get("/maps/shared") or {}).get("name")  # 지금 공유 지도
    if shared == c["clean_map"]:  # 이미 공유 지도면
        st.caption("🗺 지금 공유 지도예요")  # 안내
    elif st.button("🗺 공유 지도로 쓰기", key=f"{robot_id}_use_shared_{c['clean_map']}", help="두 로봇의 위치 추정 기본 지도로 정해요 (위치 추정을 다시 켜야 적용)"):  # 버튼
        if api_post("/maps/shared", {"name": c["clean_map"]}):  # 정하기
            st.toast(f'🗺 공유 지도 → {c["clean_map"]} (위치 추정을 다시 켜면 적용돼요)', icon="🗺")  # 알림
            st.rerun()  # 다시 그리기


def explore_panel(robot_id: str):  # 16단계: 자율 탐색 시작 / 정지 + 진행 상황
    st.markdown("#### 🤖 자율 탐색")  # 작은 제목
    try:  # 서버가 꺼져 있을 수 있으니
        r = requests.get(f"{API_URL}/robots/{robot_id}/explore", timeout=2)  # 진행 상황 (핑키 터미널을 안 써서 빠름)
        e = r.json() if r.status_code == 200 else {}  # 상태
    except requests.RequestException:  # 연결 실패
        e = {}  # 모름
    running = bool(e.get("running"))  # 탐색 중인지
    st.markdown(f'**상태** {EXPLORE_PHASE.get(e.get("phase", "idle"), e.get("phase"))}')  # 단계
    if e.get("goals_sent") is not None:  # 한 번이라도 시작했으면
        st.caption(  # 숫자 한 줄
            f'목표 {e["goals_sent"]}곳 · 실패 {e["failed"]} (포기 {e.get("given_up", 0)}곳) · 뒤로 빼기 {e.get("backups", 0)} · 남은 경계 {e["frontiers"] if e["frontiers"] is not None else "-"} · {e["elapsed_s"] if not running else "…"}초'  # 보낸 목표 · 실패 · 남은 프론티어 · 걸린 시간
        )  # caption 끝
    if e.get("message") and not running:  # 끝난 이유
        (st.error if e.get("phase") == "error" else st.info)(e["message"])  # 오류면 빨강, 아니면 파랑
    if e.get("saved_map"):  # 자동 저장한 지도
        st.success(f'지도 저장 → {e["saved_map"]}')  # 이름 (SLAM 칸의 "저장된 지도"에서 불러올 수 있음)
        clean_candidate(robot_id, e)  # 자동으로 다듬은 후보 + 점수 + 🗺 공유 지도로 쓰기
    minutes = st.number_input("시간 제한 (분)", 1, 30, 8, key=f"{robot_id}_explore_min", disabled=running)  # 최대 탐색 시간
    c1, c2 = st.columns(2)  # 시작 | 정지
    if c1.button("▶ 탐색 시작", key=f"{robot_id}_explore_start", disabled=running, width="stretch"):  # 탐색 중이 아닐 때만
        if api_post(f"/robots/{robot_id}/explore/start?max_minutes={minutes}", {}, timeout=10):  # 시작 요청 (바로 돌아옴)
            st.rerun()  # 바로 갱신 (버튼 상태 · SLAM 칸도 같이)
    if c2.button("■ 정지", key=f"{robot_id}_explore_stop", disabled=not running, width="stretch", type="primary"):  # 탐색 중일 때만
        if api_post(f"/robots/{robot_id}/explore/stop", {}, timeout=10):  # 정지 요청
            st.rerun()  # 바로 갱신 (버튼 상태 · SLAM 칸도 같이)
    was = st.session_state.get(f"{robot_id}_explore_was_running", False)  # 지난번에 탐색 중이었는지
    st.session_state[f"{robot_id}_explore_was_running"] = running  # 이번 값 기억
    if was and not running:  # 방금 끝났으면
        st.rerun(scope="app")  # 화면 전체 갱신 (SLAM 상태 · 저장된 지도 목록에 새 지도 반영)
    st.caption("bringup 만 켜 두면 SLAM · Nav2 는 자동으로 켜져요. 제자리 한 바퀴 → 가까운 경계부터 돌아다니고, 다 보면 멈춘 뒤 지도를 저장해요.")  # 사용법


def robot_tab(robot_id: str, fires_title: str, **fire_filter):  # 로봇 한 대 탭: 상태 → 보기(카메라 · 라이다 · 지도) → 조작 → 화재
    robot_card(robot_id, wide=True)  # 1줄: 상태 (2초마다)
    with st.container(horizontal=True):  # 2줄: 보기 3칸 (같은 너비 · 같은 높이)
        for draw in (camera_card, lidar_card, map_card):  # 칸마다
            with st.container(border=True, height="stretch"):  # 테두리 상자 (줄 높이에 맞춰 늘어남)
                draw(robot_id)  # 그리기
    with st.container(horizontal=True):  # 3줄: 조작 3칸
        panels = (teleop_panel, slam_panel, localization_panel, explore_panel, buzzer_panel)  # 칸들 (16단계: 자율 탐색, 19단계: pinky2 와 같은 지도로 위치 추정)
        if robot_id == "pinky2":  # 17단계: 저장된 지도 위 포인트 이동은 일단 pinky2 만
            panels = (teleop_panel, localization_panel, slam_panel, buzzer_panel)  # 자율 탐색 대신 위치 추정 칸 (탐색은 pinky1 의 일)
        for draw in panels:  # 칸마다
            with st.container(border=True, height="stretch"):  # 테두리 상자
                draw(robot_id)  # 그리기
    with st.container(border=True):  # 4줄: 이 로봇과 관련된 화재
        st.markdown(f"#### {fires_title}")  # 제목
        fire_panel(**fire_filter, editable=True)  # reporter=... 또는 assignee=... 로 거른 화재 목록 (체크박스 + 지우기 버튼: pinky1 · pinky2 같게)


def lidar_card(robot_id: str):  # 라이다 칸: 제목 + 그림 (1초마다)
    st.markdown("#### 📡 라이다")  # 제목
    lidar_view(robot_id)  # 그림


def map_card(robot_id: str):  # 지도 칸: 제목 + SLAM 지도 (1초마다)
    st.markdown("#### 🗺 지도")  # 제목
    map_view(robot_id)  # 그림
    if robot_id == "pinky1":  # 19단계: 탐사 로봇은 지도 아래에 탐색 버튼
        patrol_controls(robot_id)  # 🔍 탐색 시작 · ⏹ 멈춤 + 진행


PATROL_PHASE = {"idle": "⚪ 대기", "starting": "🟡 준비 중", "moving": "🟢 이동 중", "looking": "👀 둘러보는 중", "approaching": "🎯 다가가서 확인 중 (20 cm 앞까지)",  # 19단계: 순찰 단계 → 화면 글자
                "done": "✅ 탐색 완료", "stopped": "⏹ 멈춤", "error": "❌ 오류"}  # 끝


@st.fragment(run_every=2)  # 2초마다 진행 상황만 다시 그림
def patrol_controls(robot_id: str):  # 19단계: 저장된 지도 전체를 돌며 둘러보기 (pinky1 탐색)
    try:  # 서버가 꺼져 있을 수 있으니
        r = requests.get(f"{API_URL}/robots/{robot_id}/patrol", timeout=2)  # 진행 상황
        e = r.json() if r.status_code == 200 else {}  # 상태
    except requests.RequestException:  # 연결 실패
        e = {}  # 모름
    running = bool(e.get("running"))  # 도는 중인지
    with st.container(horizontal=True, vertical_alignment="center"):  # 버튼 + 상태 한 줄
        if running:  # 도는 중이면
            if st.button("⏹ 탐색 멈춤", key=f"{robot_id}_patrol_stop", type="primary"):  # 멈춤 (그 자리에 섬)
                api_post(f"/robots/{robot_id}/patrol/stop", {}, timeout=15)  # 멈춤 요청
                st.rerun(scope="fragment")  # 바로 갱신
        elif st.button("🔍 탐색 시작", key=f"{robot_id}_patrol_start", type="primary", help="지도 전체를 칸마다 돌며 네 방향을 둘러봐요 (화재 · 요구조자를 찾으면 자동 보고). 다 돌면 홈으로 와요"):  # 시작
            if api_post(f"/robots/{robot_id}/patrol/start", {}, timeout=15):  # 시작 요청 (바로 돌아옴)
                st.rerun(scope="fragment")  # 바로 갱신
        st.markdown(f'{PATROL_PHASE.get(e.get("phase", "idle"), e.get("phase"))} · {e.get("done", 0)}/{e.get("total", 0)}곳 · {e.get("elapsed_s", 0)}초')  # 진행
    if e.get("message") and not running:  # 끝난 이유
        (st.error if e.get("phase") == "error" else st.info)(e["message"])  # 오류면 빨강
    if e.get("last_check"):  # 19단계: 마지막으로 다가가서 확인한 결과
        st.caption(f'🎯 확인 {e.get("found", 0)}곳 · 마지막: {e["last_check"]}')  # 예: #3 화재 확인 (0.048 m)


with st.sidebar:  # 왼쪽 사이드바
    st.header("🔌 서버")  # 소제목
    if api_get("/health") is not None:  # 서버가 살아 있으면
        st.success(f"연결됨 · {API_URL}")  # 연결 상태 표시
    st.divider()  # 구분선
    st.header("📡 로봇 연결")  # 소제목
    link_panel()  # 3초마다 갱신되는 연결 상태
    st.divider()  # 구분선
    with st.expander("🧯 테스트 발견 보고"), st.form("fire_form", border=False):  # 테스트용이라 접어 둠 (화재 탐지가 생기기 전까지 손으로 보고)  # 입력을 모았다가 버튼을 누를 때 한 번에 처리
        robot_id = st.selectbox("보고 로봇", ["pinky1", "pinky2"])  # 보고하는 로봇 (보통 pinky1)
        kind = st.radio("종류", list(KIND_KO), format_func=KIND_KO.get, horizontal=True)  # 18단계: 화재 · 요구조자
        c1, c2 = st.columns(2)  # x, y 를 나란히
        x = c1.number_input("x [m]", value=1.0, step=0.1, format="%.2f")  # 화재 x 좌표
        y = c2.number_input("y [m]", value=0.5, step=0.1, format="%.2f")  # 화재 y 좌표
        confidence = st.slider("신뢰도", 0.0, 1.0, 0.8)  # 탐지 신뢰도 0~1
        if st.form_submit_button("🔥 보고하기", type="primary"):  # 버튼을 눌렀을 때만 실행 (primary: 테마 강조색 = 핑크 버튼)
            body = {"robot_id": robot_id, "confidence": confidence, "position": {"x": x, "y": y}, "kind": kind}  # FireCreate 모양의 요청 본문
            try:  # 서버가 꺼져 있을 수 있으니
                r = requests.post(API_URL + "/fires", json=body, timeout=2)  # POST /fires
            except requests.RequestException:  # 요청 자체가 실패하면
                st.error("서버에 연결할 수 없습니다.")  # 안내
            else:  # 요청이 성공했으면 (응답 코드 확인)
                if r.status_code == 201:  # 새로 만들어졌으면
                    st.success(f'새 화재 #{r.json()["id"]} 등록')  # 새 화재 안내
                elif r.status_code == 200:  # 0.5 m 안의 기존 화재와 합쳐졌으면
                    fire = r.json()  # 갱신된 화재 지점
                    st.info(f'기존 화재 #{fire["id"]} 갱신 (본 횟수 {fire["seen_count"]})')  # 합쳐졌다는 안내
                else:  # 404, 422 등
                    st.error(str(r.json()["detail"]))  # 서버가 알려 준 이유 표시

tab_all, tab_p1, tab_p2, tab_setup = st.tabs(  # 탭 4개 (선택된 탭 정보는 key 로 기억)
    ["🏠 전체", "🔍 pinky1", "🚒 pinky2", "🛠 로봇 관제"],  # 탭 이름
    key="robot_tab",  # 선택 상태를 기억할 이름 (폼을 제출해도 보던 탭 유지)
    on_change="rerun",  # 탭을 바꾸면 다시 실행 → 선택된 탭 내용만 실행 (안 보이는 탭의 카메라는 연결 안 함)
)  # st.tabs 끝

MISSION_KO = {  # 임무 단계 영문값 → 화면 글자
    "idle": "⚪ 대기", "starting": "🟡 시작 중", "prepare": "🧰 준비 중", "patrol": "🔍 pinky1 순찰 중", "home1": "🏠 pinky1 홈으로",  # 앞 단계
    "dispatch": "🚒 pinky2 출동 중", "home2": "🏠 pinky2 홈으로", "done": "✅ 임무 끝", "stopped": "⏹ 멈춤", "error": "🔴 중단",  # 뒤 단계
}  # MISSION_KO 끝


@st.fragment(run_every=2)  # 2초마다 이 칸만 다시 그림 (임무 진행 상황)
def mission_panel():  # 20단계: 임무를 한 번에 (준비 → pinky1 순찰 → 홈 → pinky2 출동 → 홈)
    info = api_get("/mission") or {}  # 임무 상태
    running = info.get("running", False)  # 하는 중인지
    with st.container(horizontal=True, vertical_alignment="center"):  # 제목 + 버튼 한 줄
        st.markdown("#### 🚀 임무")  # 작은 제목
        if st.button("🚀 임무 시작", key="mission_start", type="primary", disabled=running, help="두 로봇 준비 (공유 지도로 위치 추정 · 라이다로 위치 잡기 · Nav2) → pinky1 순찰 → 홈 → pinky2 출동 → 홈. 두 로봇을 경기장 안에 두고 누르세요 (바퀴가 움직여요)"):  # 시작
            if api_post("/mission/start", {}):  # 보내기
                st.toast("🚀 임무 시작!", icon="🚀")  # 알림
                st.rerun(scope="fragment")  # 바로 다시 그림
        if st.button("⏹ 임무 멈춤", key="mission_stop", disabled=not running, help="두 로봇 모두 그 자리에 서요 (발견 지점은 남아요)"):  # 멈춤
            if api_post("/mission/stop", {}):  # 보내기
                st.toast("⏹ 임무를 멈췄어요", icon="⏹")  # 알림
                st.rerun(scope="fragment")  # 바로 다시 그림
        if st.button("🧰 준비만", key="mission_prepare", disabled=running, help="임무는 시작하지 않고 두 로봇을 준비만 해요 (위치 추정 · 위치 잡기 · Nav2, 로봇당 30초쯤)"):  # 준비만
            for rid in ROBOT_IDS:  # 로봇마다
                res = api_post(f"/robots/{rid}/prepare", {}, timeout=120)  # 준비
                if res and res.get("pose"):  # 성공
                    st.toast(f'🧰 {rid} 준비 끝: ({res["pose"]["x"]:.2f}, {res["pose"]["y"]:.2f}) · 맞는 정도 {res["pose"]["score"]:.2f}', icon="🧰")  # 알림
    phase = info.get("phase", "idle")  # 지금 단계
    st.caption(f'{MISSION_KO.get(phase, phase)} · {info.get("message") or "🚀 임무 시작을 누르면 준비부터 홈 복귀까지 차례로 해요"} · {info.get("elapsed_s", 0)}초')  # 한 줄 요약
    if info.get("log"):  # 기록이 있으면
        with st.expander("임무 기록", expanded=running):  # 접었다 폈다
            st.text("\n".join(info["log"]))  # 단계별 한 줄씩


if tab_all.open:  # 전체 탭을 보고 있을 때만
    with tab_all:  # 전체 탭 안에
        mission_panel()  # 20단계: 임무 한 번에
        st.divider()  # 구분선
        cols = st.columns(len(ROBOT_IDS))  # 로봇 수만큼 나란히
        for col, rid in zip(cols, ROBOT_IDS):  # 칸과 로봇을 짝지어
            with col:  # 그 칸 안에
                robot_card(rid)  # 상태 카드
        st.divider()  # 구분선
        with st.container(horizontal=True, vertical_alignment="center"):  # 제목 + 버튼 한 줄
            st.markdown("#### 🚨 전체 발견 지점 (화재 · 요구조자)")  # 작은 제목
            if st.button("🚒 pinky2 출동", key="all_dispatch", type="primary", help="발견 지점을 모두 pinky2 포인트로 → 가까운 곳부터 반시계"):  # 18단계: 출동
                res = api_post("/robots/pinky2/dispatch", {})  # 발견 지점 → 포인트
                if res:  # 성공
                    st.toast(f'🚒 출동! {len(res["points"])}곳', icon="🚒")  # 알림
            if st.button("🧹 발견 지점 지우기", key="all_clear_fires", help="발견 지점을 모두 지우고 pinky2 도 멈춰요"):  # 18단계: 다시 시작
                if api_delete("/fires") is not None:  # 비우기
                    st.toast("🧹 발견 지점을 모두 지웠어요", icon="🧹")  # 알림
        fire_panel()  # 거르지 않은 전체 목록

if tab_p1.open:  # pinky1 탭을 보고 있을 때만
    with tab_p1:  # pinky1 탭 안에
        robot_tab("pinky1", "🔍 pinky1 이 찾은 화재 · 요구조자", reporter="pinky1")  # 탐사 로봇: 자기가 보고한 화재

if tab_p2.open:  # pinky2 탭을 보고 있을 때만
    with tab_p2:  # pinky2 탭 안에
        robot_tab("pinky2", "🚒 pinky2 가 맡은 화재 · 요구조자", assignee="pinky2")  # 소화 로봇: 자기에게 배정된 화재 (8단계 출동부터 채워짐)

if tab_setup.open:  # 로봇 관제 탭을 보고 있을 때만
    with tab_setup:  # 로봇 관제 탭 안에
        st.caption("블루투스로 핑키의 Wi-Fi · ROS 도메인을 설정해요. (Pinky Studio 는 꺼 두세요)")  # 안내
        if st.button("🔍 핑키 검색 (블루투스, 약 5초)"):  # 버튼을 누르면
            with st.spinner("주변 핑키를 찾는 중..."):  # 기다리는 동안 표시
                try:  # 서버 에러 처리
                    r = requests.get(API_URL + "/setup/devices", timeout=15)  # 검색 요청
                    if r.status_code == 200:  # 성공하면
                        st.session_state["ble_devices"] = r.json()  # 결과를 기억 (탭을 다시 그려도 유지)
                    else:  # 블루투스 꺼짐 등
                        st.error(r.json().get("detail"))  # 이유 표시
                except requests.RequestException as e:  # 서버 연결 실패
                    st.error(f"서버 요청 실패: {e}")  # 안내
        found = st.session_state.get("ble_devices")  # 검색 결과
        if found:  # 있으면
            st.caption("찾은 핑키: " + ", ".join(f'{d["name"]} ({d["rssi"]} dBm)' for d in found) + "  · dBm 이 클수록(0 에 가까울수록) 가까워요")  # 목록 한 줄
        st.divider()  # 구분선 (검색 | Wi-Fi)
        wifi_panel()  # Wi-Fi 설정 (한 곳에서 로봇을 골라 적용)
        st.divider()  # 구분선 (Wi-Fi | 로봇 카드)
        left, right = st.columns(2)  # pinky1 | pinky2
        with left:  # 왼쪽
            setup_panel("pinky1", default_domain=11)  # 탐사 로봇
        with right:  # 오른쪽
            setup_panel("pinky2", default_domain=12)  # 소화 로봇
