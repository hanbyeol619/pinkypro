"""핑키 카메라 스트리머(:5000) 를 부팅할 때 자동으로 켜기 (핑키 사용자 crontab 의 @reboot, sudo 필요 없음)

원래는 블루투스 set_camera 명령으로만 켜져서, 핑키를 다시 켜면 카메라가 꺼진 채였음.
스트리머는 /opt/pinky-camera/camera_server.py (설정: /etc/pinky-camera/config.json — 블루투스로 정한 해상도 · fps 그대로 씀)
사용: .venv/bin/python tools/camera_autostart.py 192.168.204.61 192.168.204.63      (지우기: --remove)
"""  # 모듈 설명 (docstring)

import asyncio  # 비동기 실행
import sys  # 명령줄 인자
from pathlib import Path  # 경로

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))  # 프로젝트 폴더 → app 패키지 불러오기
from app import robot_shell  # noqa: E402  핑키 Jupyter 터미널로 명령 실행

MARK = "# hotpinky-camera"  # crontab 줄 표시 (찾기 · 지우기용)
LINE = f"@reboot sleep 20 && pgrep -f camera_server.py >/dev/null || /usr/bin/python3 /opt/pinky-camera/camera_server.py >> /tmp/pinky-camera.log 2>&1 {MARK}"  # 부팅 20초 뒤 (네트워크 · 카메라 준비), 이미 켜져 있으면 안 켬


async def main(ips: list[str], remove: bool):  # 로봇마다 crontab 고치기
    for ip in ips:  # 로봇마다
        keep = f"crontab -l 2>/dev/null | grep -v '{MARK}'"  # 우리 줄을 뺀 나머지 (다른 줄은 그대로)
        cmd = f"({keep}) | crontab -" if remove else f"({keep}; echo '{LINE}') | crontab -"  # 지우기 / 다시 넣기 (두 번 해도 한 줄만)
        out = await robot_shell.run(ip, f"{cmd}; crontab -l 2>/dev/null | grep -c '{MARK}'; systemctl is-active cron")  # 실행 + 확인 (줄 수, cron 동작 여부)
        print(f"{ip}: 자동 시작 줄 {out.split()[0]}개, cron {out.split()[-1]}")  # 결과


if __name__ == "__main__":  # 직접 실행했을 때
    args = [a for a in sys.argv[1:] if not a.startswith("--")]  # IP 들
    if not args:  # 없으면
        sys.exit(__doc__)  # 사용법
    asyncio.run(main(args, "--remove" in sys.argv))  # 실행
