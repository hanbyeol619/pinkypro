"""탐색이 끝난 SLAM 지도를 자동으로 다듬기 (공유 지도 후보 만들기, Docs/5일차 정리).

원본 explore_<시각> → 똑바로 세우기 (tools/map_align.py straighten) → 벽 직선으로 (tools/clean_map.py) → explore_<시각>_clean
품질 점수 2개도 계산해서 사람이 보고 "공유 지도로 쓰기" 를 누를지 정하게 함 (원본이 일그러졌으면 다듬어도 틀린 지도라서 자동 교체는 안 함)
  wall_match  : 원본(똑바로 세운) 벽 칸 중 다듬은 벽 4 cm 안에 있는 비율 — 두 겹 벽 · 휘어진 벽이 많으면 낮음
  shared_match: 원본을 지금 공유 지도에 맞췄을 때 벽이 5 cm 안에 겹치는 비율 — 경기장이 그대로면 높아야 정상
"""  # 모듈 설명 (docstring)

import importlib.util  # tools/map_align.py 를 모듈로 불러오기 (tools 는 패키지가 아니라서)
import subprocess  # tools 스크립트 실행
import sys  # 지금 파이썬 (서버 venv)
from pathlib import Path  # 파일 경로

import cv2  # 거리 변환
import numpy as np  # 배열

TOOLS = Path(__file__).resolve().parent.parent / "tools"  # 프로젝트/tools
_spec = importlib.util.spec_from_file_location("map_align", TOOLS / "map_align.py")  # map_align 불러오기 준비
map_align = importlib.util.module_from_spec(_spec)  # 모듈
_spec.loader.exec_module(map_align)  # 실행 (함수들 정의)


def _run(*args: str):  # tools 스크립트 실행, 실패하면 마지막 출력과 함께 에러
    p = subprocess.run([sys.executable, *args], capture_output=True, text=True, timeout=120)  # 실행 (최대 2분)
    if p.returncode != 0:  # 실패
        raise RuntimeError((p.stderr or p.stdout).strip().splitlines()[-1] if (p.stderr or p.stdout) else "실패")  # 마지막 줄
    return p.stdout  # 출력


def wall_match(a_yaml: Path, b_yaml: Path, tol: float = 0.04) -> float:  # a 의 벽 칸 중 b 의 벽 tol 안에 있는 비율 (두 지도는 같은 좌표계)
    ai, ares, aox, aoy, _ = map_align.load(a_yaml)  # a
    bi, bres, box_, boy, _ = map_align.load(b_yaml)  # b
    pts = map_align.occ_points(ai, ares, aox, aoy)  # a 의 벽 점 [m]
    if len(pts) == 0:  # 벽이 없으면
        return 0.0  # 0
    dist = cv2.distanceTransform((bi >= 50).astype(np.uint8), cv2.DIST_L2, 3) * bres  # b 의 벽까지 거리 [m]
    H, W = bi.shape  # 크기
    c = ((pts[:, 0] - box_) / bres).astype(int)  # 열
    r = (H - 1 - ((pts[:, 1] - boy) / bres)).astype(int)  # 행
    ok = (c >= 0) & (c < W) & (r >= 0) & (r < H)  # 안쪽
    d = np.full(len(pts), 9.9)  # 밖 = 멀다
    d[ok] = dist[r[ok], c[ok]]  # 거리
    return float(np.mean(d < tol))  # 비율


def auto_clean(map_dir: Path, raw: str, shared: str | None) -> dict:  # 원본 지도 이름 → 다듬은 후보 + 점수 (오래 걸리니 스레드에서 부름)
    raw_yaml = map_dir / f"{raw}.yaml"  # 원본
    straight, clean = f"{raw}_straight", f"{raw}_clean"  # 중간 · 결과 이름
    try:  # 중간 파일은 꼭 지우기
        out = _run(str(TOOLS / "map_align.py"), "straighten", str(raw_yaml), straight)  # 똑바로 세우기
        theta = float(out.split("theta_deg=")[1].split()[0])  # 돌린 각도 [°]
        _run(str(TOOLS / "clean_map.py"), str(map_dir / f"{straight}.yaml"), clean)  # 벽 직선으로 → <raw>_clean
        result = {"clean_map": clean, "theta_deg": theta,  # 결과 이름, 돌린 각도
                  "wall_match": round(wall_match(map_dir / f"{straight}.yaml", map_dir / f"{clean}.yaml"), 3)}  # 원본 ↔ 다듬은 벽 일치
    finally:  # 성공 · 실패 상관없이
        for ext in ("pgm", "yaml"):  # 중간 파일
            (map_dir / f"{straight}.{ext}").unlink(missing_ok=True)  # 지우기
    if shared and (map_dir / f"{shared}.yaml").exists() and shared != clean:  # 비교할 공유 지도가 있으면
        _, _, near = map_align.register(raw_yaml, map_dir / f"{shared}.yaml")  # 원본을 공유 지도에 맞추기 → 5 cm 안 비율
        result["shared"], result["shared_match"] = shared, round(float(near), 3)  # 기록
    good = result["wall_match"] >= 0.9 and result.get("shared_match", 1.0) >= 0.85  # 둘 다 높으면 쓸 만함
    result["verdict"] = "좋음" if good else "확인 필요"  # 판정 (사람이 최종 결정)
    return result  # 결과


def render_png(pgm: Path, scale: int = 3) -> bytes:  # 지도 그림(pgm) → 보기 좋은 PNG (벽 진하게, 모름 회색)
    img = cv2.imread(str(pgm), cv2.IMREAD_GRAYSCALE)  # 읽기
    if img is None:  # 없음
        raise FileNotFoundError(pgm)  # 에러
    out = np.full((*img.shape, 3), (225, 225, 225), np.uint8)  # 기본: 모름 (연회색)
    out[img >= 250] = (255, 255, 255)  # 빈 곳: 흰색
    out[img < 50] = (60, 40, 50)  # 벽: 진한 색
    out = cv2.resize(out, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)  # 크게 (칸이 또렷하게)
    return cv2.imencode(".png", out)[1].tobytes()  # PNG 바이트
