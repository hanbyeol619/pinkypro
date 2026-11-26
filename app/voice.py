"""18단계: 노트북 스피커로 안내 음성 내기

- 문장은 2개로 정해져 있어서 mp3 로 미리 만들어 둠 (app/voice/*.mp3, 저장소에 포함)
- 다시 만들기: .venv/bin/python -m app.voice   (gTTS 필요: .venv/bin/pip install gTTS, 인터넷 필요)
- 재생: GStreamer(gst-launch-1.0) → 없으면 spd-say(espeak-ng 한국어, 기계음) 로 글자를 직접 읽음
"""
import shutil  # 프로그램이 설치돼 있는지 찾기 (which)
import subprocess  # 재생 프로그램 실행
import threading  # 두 소리가 겹치지 않게 막는 자물쇠
from pathlib import Path  # 파일 경로

VOICE_DIR = Path(__file__).parent / "voice"  # mp3 폴더 (app/voice)
LINES = {  # 종류 → 안내 문장
    "person": "요구조자 발견! 조치하겠습니다.",  # 요구조자
    "fire": "화재상황 발견! 지금부터 화재 진압하겠습니다.",  # 화재
    "found_person": "요구조자 발견!",  # 21단계: 탐사 로봇이 요구조자를 확인했을 때
    "found_fire": "화재상황 발견!",  # 21단계: 탐사 로봇이 화재를 확인했을 때
    "search": "탐색을 시작합니다.",  # 20단계: 탐사 로봇이 순찰을 시작할 때
    "dispatch": "출동합니다.",  # 20단계: 출동 로봇이 출발할 때
}  # LINES 끝
play_lock = threading.Lock()  # 한 번에 하나만 재생 (두 문장을 이어서 말할 때 겹치지 않게)


def voice_file(kind: str) -> Path:  # 종류의 mp3 경로
    return VOICE_DIR / f"{kind}.mp3"  # 예: app/voice/fire.mp3


def make_files(overwrite: bool = False):  # mp3 만들기 (처음 한 번, 인터넷 필요)
    from gtts import gTTS  # 필요할 때만 불러옴 (서버 실행에는 필요 없음)
    VOICE_DIR.mkdir(exist_ok=True)  # 폴더
    for kind, text in LINES.items():  # 문장마다
        path = voice_file(kind)  # 저장할 곳
        if path.exists() and not overwrite:  # 이미 있으면
            continue  # 건너뜀
        gTTS(text, lang="ko").save(str(path))  # 구글 TTS → mp3
        print(f"만듦: {path}")  # 안내


def speak(kind: str) -> bool:  # 안내 음성 재생 (끝날 때까지 기다림) → 재생했으면 True
    text = LINES.get(kind)  # 문장
    if text is None:  # 모르는 종류
        return False  # 안 함
    path = voice_file(kind)  # mp3
    with play_lock:  # 앞 소리가 끝날 때까지 기다림
        try:  # 재생 프로그램이 없거나 실패할 수 있으니
            if path.exists() and shutil.which("gst-launch-1.0"):  # mp3 + GStreamer 가 있으면
                cmd = ["gst-launch-1.0", "-q", "playbin", f"uri={path.resolve().as_uri()}"]  # playbin: 파일 종류를 알아서 풀어서 기본 스피커로
            elif shutil.which("spd-say"):  # 없으면 글자 읽기
                cmd = ["spd-say", "-w", "-l", "ko", text]  # -w: 다 읽을 때까지 기다림
            else:  # 둘 다 없음
                print(f"[음성] 재생 프로그램이 없어요: {text}")  # 글자로만
                return False  # 못 함
            subprocess.run(cmd, timeout=20, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)  # 재생 (최대 20초)
            return True  # 재생함
        except (OSError, subprocess.TimeoutExpired) as e:  # 실패
            print(f"[음성] 재생 실패 ({e}): {text}")  # 로그
            return False  # 못 함


if __name__ == "__main__":  # python -m app.voice: mp3 다시 만들고 들어 보기
    make_files(overwrite=True)  # 만들기
    for k in LINES:  # 종류마다
        speak(k)  # 들어 보기
