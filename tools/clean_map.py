"""SLAM 지도 다듬기: 잡음 제거 → 벽을 가로/세로 직선으로 → 끊긴 곳 잇기 → 바깥 사각형 닫기 → 밖은 모름
사용: python3 tools/clean_map.py data/maps/NewTest.yaml NewTest_clean   (원본은 그대로, data/maps/NewTest_clean.pgm · .yaml 생성)
"""
import re
import sys
from pathlib import Path

import cv2
import numpy as np

FREE, UNKNOWN, OCC = 254, 205, 0
GAP = 6         # 같은 줄에서 이만큼(칸) 이하로 끊긴 벽은 이어 붙임 (12 cm)
SNAP = 3        # 같은 벽으로 볼 줄 거리 (칸)
MIN_LEN = 5     # 이보다 짧은 벽 조각은 버림 (칸)
THICK = 2       # 다시 그릴 벽 두께 (칸) = 4 cm


def load(yaml_path: Path):
    meta = yaml_path.read_text()
    pgm = yaml_path.parent / re.search(r"image:\s*(\S+)", meta)[1]
    d = pgm.read_bytes()
    h = re.match(rb"P5\s+(?:#.*\s+)*(\d+)\s+(\d+)\s+(\d+)\s", d)
    w, hh = int(h[1]), int(h[2])
    return meta, np.frombuffer(d[h.end():], np.uint8).reshape(hh, w).copy()


def segments(occ: np.ndarray, axis: int):
    """axis=0: 가로벽 (행마다), axis=1: 세로벽 (열마다) → [(줄 위치, 시작, 끝)]"""
    k = np.ones((1, MIN_LEN), np.uint8) if axis == 0 else np.ones((MIN_LEN, 1), np.uint8)
    line = cv2.morphologyEx(occ, cv2.MORPH_OPEN, k)  # 그 방향으로 MIN_LEN 이상 이어진 것만
    n, lab, stats, _ = cv2.connectedComponentsWithStats(line, connectivity=8)
    segs = []
    for i in range(1, n):
        x, y, w, h, _ = stats[i]
        ys, xs = np.nonzero(lab == i)
        if axis == 0:
            segs.append([float(np.median(ys)), x, x + w - 1])
        else:
            segs.append([float(np.median(xs)), y, y + h - 1])
    return segs


def merge(segs):
    """줄 위치가 SNAP 안이고 구간이 GAP 안으로 붙어 있으면 하나로"""
    segs = sorted(segs, key=lambda s: s[0])
    groups = []
    for s in segs:
        for g in groups:
            if abs(g["pos"] - s[0]) <= SNAP and s[1] <= g["b"] + GAP and s[2] >= g["a"] - GAP:
                g["a"], g["b"] = min(g["a"], s[1]), max(g["b"], s[2])
                g["ps"].append((s[0], s[2] - s[1] + 1))
                g["pos"] = sum(p * l for p, l in g["ps"]) / sum(l for _, l in g["ps"])
                break
        else:
            groups.append({"pos": s[0], "a": s[1], "b": s[2], "ps": [(s[0], s[2] - s[1] + 1)]})
    return groups


def main():
    src = Path(sys.argv[1]); name = sys.argv[2]
    meta, a = load(src)
    occ = (a < 100).astype(np.uint8)
    # 1) 잡음: 4칸 미만 덩어리 제거
    n, lab, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < 4:
            occ[lab == i] = 0
    # 2) 가로 · 세로 벽 찾기 + 합치기 (두 번 돌려서 이어진 것끼리 또 합침)
    hor = merge([[g["pos"], g["a"], g["b"]] for g in merge(segments(occ, 0))])
    ver = merge([[g["pos"], g["a"], g["b"]] for g in merge(segments(occ, 1))])
    H, W = a.shape
    # 3) 바깥 사각형 = 가장 바깥쪽 긴 벽들
    long_h = [g for g in hor if g["b"] - g["a"] > W * 0.4]
    long_v = [g for g in ver if g["b"] - g["a"] > H * 0.4]
    top, bot = round(min(g["pos"] for g in long_h)), round(max(g["pos"] for g in long_h))
    left, right = round(min(g["pos"] for g in long_v)), round(max(g["pos"] for g in long_v))
    out = np.full_like(a, UNKNOWN)
    out[top:bot + 1, left:right + 1] = FREE  # 안쪽 = 빈 곳
    t = THICK

    def hline(y, x0, x1):
        out[max(y, 0):y + t, max(x0, 0):x1 + 1] = OCC

    def vline(x, y0, y1):
        out[max(y0, 0):y1 + 1, max(x, 0):x + t] = OCC

    hline(top, left, right + t - 1); hline(bot - t + 1, left, right + t - 1)
    vline(left, top, bot); vline(right - t + 1, top, bot)
    inner = 0
    for g in hor:  # 안쪽 가로벽: 바깥벽 가까이 끝나면 바깥벽까지 붙임
        y = round(g["pos"])
        if y - top <= SNAP or bot - y <= SNAP:
            continue
        x0 = left if g["a"] - left <= GAP else g["a"]
        x1 = right if right - g["b"] <= GAP else g["b"]
        hline(y - t // 2, x0, x1); inner += 1
    for g in ver:
        x = round(g["pos"])
        if x - left <= SNAP or right - x <= SNAP:
            continue
        y0 = top if g["a"] - top <= GAP else g["a"]
        y1 = bot if bot - g["b"] <= GAP else g["b"]
        vline(x - t // 2, y0, y1); inner += 1
    dst = src.parent / f"{name}.pgm"
    dst.write_bytes(f"P5\n{W} {H}\n255\n".encode() + out.tobytes())
    (src.parent / f"{name}.yaml").write_text(re.sub(r"image:\s*\S+", f"image: {name}.pgm", meta))
    print(f"바깥 사각형 행 {top}~{bot}, 열 {left}~{right} / 안쪽 벽 {inner}개 / 저장 {dst}")
    for g in hor:
        print(f"  가로 y={g['pos']:.1f} x {g['a']}~{g['b']}")
    for g in ver:
        print(f"  세로 x={g['pos']:.1f} y {g['a']}~{g['b']}")


if __name__ == "__main__":
    main()
