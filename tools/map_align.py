"""SLAM 지도 맞추기 (공유 지도 만들기용, Docs/5일차 정리)

1) 똑바로 세우기: 로봇 출발 방향 때문에 비스듬한 지도를 벽이 가로/세로가 되게 돌림 → clean_map.py 로 다듬을 수 있게
   python3 tools/map_align.py straighten data/maps/explore_X.yaml shared_raw
   → data/maps/shared_raw.pgm · .yaml + 돌린 각도 θ 출력.  좌표 변환: p_새 = R(−θ) · p_원래, 방향_새 = 방향_원래 − θ

2) 다른 지도를 기준 지도에 맞추기: 다른 로봇이 그린 지도가 기준 지도의 어디에 어느 방향으로 놓이는지
   python3 tools/map_align.py register data/maps/움직일.yaml data/maps/기준.yaml
   → φ, t 출력.  좌표 변환: p_기준 = R(φ) · p_움직일 + t, 방향_기준 = 방향_움직일 + φ
"""  # 모듈 설명 (docstring)

import math  # 각도
import re  # yaml 에서 값 꺼내기
import sys  # 명령줄 인자
from pathlib import Path  # 파일 경로

import cv2  # 직선 찾기 · 흐리게
import numpy as np  # 배열

FREE, UNKNOWN, OCC = 254, 205, 0  # pgm 값: 빈 곳, 모름, 벽


def load(yaml_path: Path):  # 지도 읽기 → (그림 배열, 해상도, 원점 x, 원점 y, yaml 글자)
    meta = yaml_path.read_text()  # yaml
    pgm = yaml_path.parent / re.search(r"image:\s*(\S+)", meta)[1]  # 그림 파일
    d = pgm.read_bytes()  # 바이트
    h = re.match(rb"P5\s+(?:#.*\s+)*(\d+)\s+(\d+)\s+(\d+)\s", d)  # 머리말
    img = np.frombuffer(d[h.end():], np.uint8).reshape(int(h[2]), int(h[1])).copy()  # (행, 열)
    res = float(re.search(r"resolution:\s*([\d.]+)", meta)[1])  # [m/칸]
    ox, oy = [float(v) for v in re.search(r"origin:\s*\[([^\]]+)\]", meta)[1].split(",")[:2]]  # 왼쪽 아래 칸의 좌표
    return img, res, ox, oy, meta  # 결과


def save(dst_dir: Path, name: str, img: np.ndarray, res: float, ox: float, oy: float, meta: str):  # 지도 저장 (.pgm + .yaml)
    H, W = img.shape  # 크기
    (dst_dir / f"{name}.pgm").write_bytes(f"P5\n{W} {H}\n255\n".encode() + img.tobytes())  # 그림
    meta = re.sub(r"image:\s*\S+", f"image: {name}.pgm", meta)  # 그림 이름
    meta = re.sub(r"origin:\s*\[[^\]]+\]", f"origin: [{ox:.3f}, {oy:.3f}, 0.000]", meta)  # 원점
    (dst_dir / f"{name}.yaml").write_text(meta)  # 설정


def occ_points(img, res, ox, oy):  # 벽 칸들의 지도 좌표 (N, 2) [m] (칸 가운데)
    r, c = np.nonzero(img < 50)  # 벽 칸 (행, 열)
    H = img.shape[0]  # 행 수
    return np.stack([ox + (c + 0.5) * res, oy + (H - 1 - r + 0.5) * res], axis=1)  # pgm 은 위쪽 행이 큰 y


def rot(theta):  # 2D 회전 행렬
    c, s = math.cos(theta), math.sin(theta)  # cos, sin
    return np.array([[c, -s], [s, c]])  # R(θ)


def wall_angle(img) -> float:  # 벽의 주된 방향 [rad] (−45° ~ 45°): 이만큼 돌아가 있음
    occ = (img < 50).astype(np.uint8) * 255  # 벽만
    lines = cv2.HoughLinesP(occ, 1, np.pi / 720, threshold=15, minLineLength=12, maxLineGap=3)  # 직선 조각들
    if lines is None:  # 못 찾으면
        return 0.0  # 그대로
    hist = np.zeros(360)  # 0.25° 칸 × 90° (가로·세로를 같은 방향으로 접음)
    for x1, y1, x2, y2 in lines[:, 0]:  # 조각마다
        a = math.degrees(math.atan2(-(y2 - y1), x2 - x1)) % 90  # 그림은 y 가 아래로 → 부호 바꿈, 90° 로 접기
        hist[int(a * 4) % 360] += math.hypot(x2 - x1, y2 - y1)  # 길이만큼 표
    hist = np.convolve(np.r_[hist[-4:], hist, hist[:4]], np.ones(9), "valid")  # 주변 ±1° 합치기 (원형)
    a = np.argmax(hist) / 4.0  # 가장 많은 방향 [°] (0 ~ 90)
    return math.radians(a - 90 if a > 45 else a)  # −45 ~ 45 로


def transform_map(img, res, ox, oy, R, t):  # 지도 그림을 p_새 = R·p + t 로 옮겨 그리기 → (새 그림, 새 원점)
    H, W = img.shape  # 크기
    corners = np.array([[ox, oy], [ox + W * res, oy], [ox, oy + H * res], [ox + W * res, oy + H * res]]) @ R.T + t  # 네 모서리
    nx0, ny0 = corners.min(0)  # 새 원점
    nW, nH = np.ceil((corners.max(0) - corners.min(0)) / res).astype(int) + 1  # 새 크기
    cc, rr = np.meshgrid(np.arange(nW), np.arange(nH))  # 새 칸들
    pts = np.stack([nx0 + (cc + 0.5) * res, ny0 + (nH - 1 - rr + 0.5) * res], -1)  # 새 칸 가운데 좌표
    src = (pts - t) @ R  # 원래 지도 좌표 (R⁻¹ = Rᵀ → 오른쪽에 R)
    c0 = np.floor((src[..., 0] - ox) / res).astype(int)  # 원래 열
    r0 = H - 1 - np.floor((src[..., 1] - oy) / res).astype(int)  # 원래 행
    ok = (c0 >= 0) & (c0 < W) & (r0 >= 0) & (r0 < H)  # 지도 안
    out = np.full((nH, nW), UNKNOWN, np.uint8)  # 기본: 모름
    out[ok] = img[r0[ok], c0[ok]]  # 가장 가까운 칸 값 (벽 · 빈 곳 값이 섞이지 않게)
    return out, nx0, ny0  # 결과


def straighten(src: Path, name: str):  # 1) 똑바로 세우기
    img, res, ox, oy, meta = load(src)  # 읽기
    th = wall_angle(img)  # 돌아간 각도
    out, nx0, ny0 = transform_map(img, res, ox, oy, rot(-th), np.zeros(2))  # 지도 원점 (0, 0) 을 중심으로 −θ 회전
    save(src.parent, name, out, res, nx0, ny0, meta)  # 저장
    print(f"theta_deg={math.degrees(th):.2f}  → {src.parent / name}.yaml  (p_새 = R({-math.degrees(th):.2f}°)·p, 방향 {-math.degrees(th):+.2f}°)")  # 결과


def raster(pts, res, x0, y0, W, H):  # 점들 → 칸 그림 (1 = 점 있음)
    g = np.zeros((H, W), np.float32)  # 빈 그림
    c = np.floor((pts[:, 0] - x0) / res).astype(int)  # 열
    r = np.floor((pts[:, 1] - y0) / res).astype(int)  # 행 (여기서는 아래가 0)
    ok = (c >= 0) & (c < W) & (r >= 0) & (r < H)  # 안쪽
    g[r[ok], c[ok]] = 1.0  # 표시
    return g  # 결과


def register(moving: Path, fixed: Path):  # 2) 다른 지도를 기준 지도에 맞추기 (회전은 1° → 0.1° 로 찾고, 이동은 FFT 상관으로)
    mi, mres, mox, moy, _ = load(moving)  # 움직일 지도
    fi, fres, fox, foy, _ = load(fixed)  # 기준 지도
    res = fres  # 기준 해상도
    mp, fp = occ_points(mi, mres, mox, moy), occ_points(fi, fres, fox, foy)  # 벽 점들
    pad = 1.5  # [m] 여유 (움직일 지도가 기준 밖으로 걸쳐도 되게)
    x0, y0 = fp.min(0) - pad  # 그림 원점
    W, H = (np.ceil((fp.max(0) - fp.min(0) + 2 * pad) / res).astype(int) + 1)  # 그림 크기
    F = cv2.GaussianBlur(raster(fp, res, x0, y0, W, H), (0, 0), 1.5)  # 기준 벽 (조금 흐리게 → 몇 cm 어긋나도 점수)
    FF = np.fft.rfft2(F)  # 기준 FFT
    mc = mp.mean(0)  # 움직일 지도 벽의 가운데

    def score(phi):  # 회전 φ 에서 가장 좋은 이동과 점수
        q = (mp - mc) @ rot(phi).T  # 가운데 기준으로 회전
        qc = -q.min(0)  # 그림 안으로 옮김
        M = raster(q + qc, res, 0, 0, W, H)  # 회전한 벽 그림 (왼쪽 아래 = 0)
        corr = np.fft.irfft2(FF * np.conj(np.fft.rfft2(M)), s=F.shape)  # 모든 이동의 겹침 (원형 상관)
        r, c = np.unravel_index(np.argmax(corr), corr.shape)  # 가장 많이 겹치는 이동 (칸)
        shift = np.array([c, r]) * res  # 칸 이동 → m
        # (q + qc) 를 기준 그림에 놓고 shift 만큼 밀면 기준 벽과 겹침 → p_기준 = q + qc + (x0, y0) + shift
        t_total = qc + np.array([x0, y0]) + shift  # 회전한 점에 더할 값
        return corr[r, c] / len(mp), t_total  # 점수 (점 하나당), 이동

    best = max(((score(math.radians(a)), math.radians(a)) for a in range(0, 360)), key=lambda z: z[0][0])  # 1° 단위
    a0 = best[1]  # 대략 각도
    best = max(((score(a0 + math.radians(d / 10)), a0 + math.radians(d / 10)) for d in range(-10, 11)), key=lambda z: z[0][0])  # 0.1° 단위
    (sc, t_total), phi = best  # 결과
    t = t_total - rot(phi) @ mc  # p_기준 = R(φ)(p − mc) + t_total = R(φ)p + (t_total − R(φ)mc)
    q = mp @ rot(phi).T + t  # 확인: 옮긴 벽
    d = cv2.distanceTransform((raster(fp, res, x0, y0, W, H) == 0).astype(np.uint8), cv2.DIST_L2, 3) * res  # 기준 벽까지 거리 [m]
    c = np.clip(((q[:, 0] - x0) / res).astype(int), 0, W - 1)  # 열
    r = np.clip(((q[:, 1] - y0) / res).astype(int), 0, H - 1)  # 행
    near = float((d[r, c] < 0.05).mean())  # 기준 벽 5 cm 안에 들어온 비율
    print(f"phi_deg={math.degrees(phi):.2f} tx={t[0]:.3f} ty={t[1]:.3f} score={sc:.3f} near5cm={near:.2f}")  # 결과
    return phi, t, near  # 결과


if __name__ == "__main__":  # 직접 실행했을 때
    cmd = sys.argv[1]  # straighten | register
    if cmd == "straighten":  # 1)
        straighten(Path(sys.argv[2]), sys.argv[3])  # 똑바로
    elif cmd == "register":  # 2)
        register(Path(sys.argv[2]), Path(sys.argv[3]))  # 맞추기
    else:  # 모르는 명령
        sys.exit(__doc__)  # 사용법
