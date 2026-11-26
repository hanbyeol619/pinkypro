"""핑키 블루투스(BLE) 설정: Pinky Studio(pinky_desktop 0.2.3) 의 BLE 프로토콜을 파이썬으로 옮긴 것.

핑키 → 앱: JSON 한 줄 + '\n' 을 20바이트씩 잘라 notify (TX)
앱 → 핑키: 같은 형식으로 write (RX)
"""  # 모듈 설명 (docstring)

import asyncio  # 비동기 대기, 자물쇠(Lock), 시간 제한(wait_for)
import json  # dict ↔ JSON 문자열

SERVICE_UUID = "0000a000-0000-1000-8000-00805f9b34fb"  # 핑키의 Wi-Fi/제어용 BLE 서비스
RX_CHAR_UUID = "0000a001-0000-1000-8000-00805f9b34fb"  # RX: 앱 → 핑키 (명령을 씀)
TX_CHAR_UUID = "0000a002-0000-1000-8000-00805f9b34fb"  # TX: 핑키 → 앱 (응답을 notify 로 보냄)
NAME_PREFIX = "pinky_"  # 핑키 BLE 이름 앞부분 (pinky_6391 처럼 Wi-Fi 핫스팟 이름과 같음)
MFD_COMPANY_ID = 0xFFFF  # 이름을 manufacturer data 에도 넣어 광고함 (이름이 안 잡힐 때 대비)
CHUNK_SIZE = 20  # BLE 한 번에 보낼 수 있는 바이트 수
TERMINAL_EVENTS = {  # 이 이벤트가 오면 그 명령의 "최종 응답" 으로 봄
    "pong", "scan_result", "status", "connect_result",  # 핑, Wi-Fi 목록, 상태, Wi-Fi 연결 결과
    "domain_result", "camera_result", "camera_status", "error",  # 도메인, 카메라, 에러
}  # TERMINAL_EVENTS 끝
TIMEOUTS = {"connect": 60, "scan": 35}  # 명령별 응답 대기 시간[초]: Wi-Fi 연결·검색은 오래 걸림, 나머지는 20초

ble_lock = asyncio.Lock()  # 블루투스 어댑터는 한 번에 한 작업만 (검색과 명령이 겹치지 않게)


class BleError(Exception):  # 블루투스 작업 실패 (main.py 에서 HTTP 에러로 바꿈)
    pass  # 내용 없음, 이름으로만 구분


def _import_bleak():  # bleak 을 필요할 때만 불러옴 (설치 안 돼 있어도 서버는 켜지게)
    try:  # 설치 여부 확인
        import bleak  # 파이썬 BLE 라이브러리 (리눅스에서는 BlueZ 사용)
    except ImportError as e:  # 설치 안 돼 있으면
        raise BleError("bleak 이 설치되지 않았습니다: .venv/bin/pip install bleak") from e  # 설치 방법 안내
    return bleak  # 모듈 반환


def _device_name(device, adv) -> str | None:  # 광고 정보에서 핑키 이름 꺼내기 (핑키가 아니면 None)
    name = adv.local_name or device.name  # 광고에 실린 이름 → 없으면 BlueZ 가 기억하는 이름
    if not (name and name.startswith(NAME_PREFIX)):  # 이름으로 못 찾았으면
        raw = adv.manufacturer_data.get(MFD_COMPANY_ID)  # manufacturer data(회사 ID 0xFFFF) 에 실린 이름
        name = raw.decode("utf-8", "ignore") if raw else None  # bytes → 문자열
    return name if name and name.startswith(NAME_PREFIX) else None  # pinky_ 로 시작할 때만


async def scan_devices(timeout: float = 5.0) -> list[dict]:  # 주변 핑키 검색 → [{name, address, rssi}]
    bleak = _import_bleak()  # bleak 불러오기
    async with ble_lock:  # 다른 블루투스 작업이 끝날 때까지 기다림
        try:  # 블루투스가 꺼져 있으면 에러
            found = await bleak.BleakScanner.discover(timeout=timeout, return_adv=True)  # timeout 초 동안 광고 수집
        except Exception as e:  # BlueZ 에러 등
            raise BleError(f"블루투스 검색 실패: {e}") from e  # 이유를 담아 다시 던짐
    devices = []  # 결과 목록
    for device, adv in found.values():  # 주소 → (기기, 광고 정보)
        name = _device_name(device, adv)  # 핑키 이름
        if name:  # 핑키면
            devices.append({"name": name, "address": device.address, "rssi": adv.rssi})  # 이름, 블루투스 주소, 신호 세기(dBm)
    return sorted(devices, key=lambda d: d["name"])  # 이름 순 정렬


async def send_command(address: str, cmd: dict) -> dict:  # 핑키에 명령 1개를 보내고 최종 응답 받기 (매번 연결 → 끊기)
    bleak = _import_bleak()  # bleak 불러오기
    loop = asyncio.get_running_loop()  # 지금 실행 중인 이벤트 루프
    answer: asyncio.Future = loop.create_future()  # 최종 응답이 들어올 자리
    buf = bytearray()  # 20바이트씩 들어오는 조각을 모으는 곳

    def on_notify(_char, data: bytearray):  # 핑키가 TX 로 조각을 보낼 때마다 호출
        buf.extend(data)  # 조각 이어 붙이기
        while b"\n" in buf:  # 줄바꿈 = 메시지 하나 완성
            line, _, rest = bytes(buf).partition(b"\n")  # 첫 메시지와 나머지로 나눔
            buf[:] = rest  # 나머지만 남김
            try:  # 깨진 메시지는 무시
                evt = json.loads(line.decode("utf-8"))  # bytes → dict
            except ValueError:  # JSON 이 아니면
                continue  # 다음 메시지로
            name = evt.get("event")  # 이벤트 종류
            intermediate = cmd["cmd"] == "connect" and name == "status"  # Wi-Fi 연결 중간 보고(connecting)는 최종 응답이 아님
            if name in TERMINAL_EVENTS and not intermediate and not answer.done():  # 최종 응답이면
                answer.set_result(evt)  # 기다리던 쪽에 전달

    payload = json.dumps(cmd).encode("utf-8") + b"\n"  # dict → JSON bytes + 줄바꿈
    async with ble_lock:  # 한 번에 한 작업만
        try:  # 연결·전송 중 에러 처리
            async with bleak.BleakClient(address, timeout=15) as client:  # 핑키에 연결 (블록이 끝나면 자동으로 끊음)
                await client.start_notify(TX_CHAR_UUID, on_notify)  # 응답 받기 시작
                for i in range(0, len(payload), CHUNK_SIZE):  # 20바이트씩
                    await client.write_gatt_char(RX_CHAR_UUID, payload[i:i + CHUNK_SIZE], response=True)  # RX 에 쓰기
                return await asyncio.wait_for(answer, TIMEOUTS.get(cmd["cmd"], 20))  # 최종 응답 기다리기 (시간 초과면 TimeoutError)
        except asyncio.TimeoutError as e:  # 응답이 없으면
            raise BleError(f"핑키 응답 시간 초과 ({cmd['cmd']})") from e  # 안내
        except BleError:  # 이미 BleError 면
            raise  # 그대로
        except Exception as e:  # 연결 실패 등 (Pinky Studio 가 붙어 있거나 너무 멀 때)
            raise BleError(f"핑키 블루투스 연결 실패: {e}") from e  # 이유를 담아 다시 던짐
