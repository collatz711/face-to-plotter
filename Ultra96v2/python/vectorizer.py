# -*- coding: utf-8 -*-
"""
이미지 -> Canny -> 윤곽 -> 스텝 좌표.

노트북 셀 18/20 을 옮겼습니다.

matplotlib 백엔드를 pyplot import 보다 먼저 Agg 로 고정합니다.
헤드리스(DISPLAY 없음)에서 기본 백엔드로 두면 import 단계에서 죽습니다.
"""

import os
import time

import cv2
import matplotlib
matplotlib.use("Agg")           # 반드시 pyplot import 앞
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np               # noqa: E402

import config as C               # noqa: E402


# =====================================================================
# 윤곽 추출
# =====================================================================
def smooth_polyline(pts, win):
    if len(pts) < 5 or win < 3:
        return pts
    win = win | 1
    if len(pts) < win:
        return pts
    k = np.ones(win) / win
    out = np.stack([np.convolve(pts[:, 0], k, mode="same"),
                    np.convolve(pts[:, 1], k, mode="same")], axis=1)
    out[0], out[-1] = pts[0], pts[-1]
    return out


def rdp(pts, eps):
    """Ramer-Douglas-Peucker 점 단순화."""
    if pts is None or len(pts) < 3 or eps <= 0:
        return pts
    a = cv2.approxPolyDP(pts.reshape(-1, 1, 2).astype(np.float32), eps, False)
    return a.reshape(-1, 2).astype(np.float32)


def vectorize(img):
    """Returns: (paths[px 좌표 리스트], edge 이미지)"""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if C.BILATERAL:
        gray = cv2.bilateralFilter(gray, 9, 60, 60)
    if C.BLUR_K >= 3:
        gray = cv2.GaussianBlur(gray, (C.BLUR_K | 1, C.BLUR_K | 1), 0)

    edge = cv2.Canny(gray, C.CANNY_LO, C.CANNY_HI)
    if C.CLOSE_K >= 2:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (C.CLOSE_K, C.CLOSE_K))
        edge = cv2.morphologyEx(edge, cv2.MORPH_CLOSE, k)

    # RETR_EXTERNAL 은 눈/코/입 같은 내부 윤곽을 버리므로 RETR_LIST
    cnts, _ = cv2.findContours(edge, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

    paths = []
    for c in cnts:
        if len(c) < C.MIN_LEN:
            continue
        p = smooth_polyline(c.reshape(-1, 2).astype(np.float32), C.SMOOTH_WIN)
        p = rdp(p, C.RDP_EPS)
        if len(p) >= 2:
            paths.append(p)

    paths.sort(key=lambda p: -len(p))
    return paths[:C.MAX_PATHS], edge


def order_paths(paths):
    """펜 UP 이동을 줄이는 greedy 정렬 (획 뒤집기 허용)."""
    if not paths:
        return []
    rem = list(paths)
    out = [rem.pop(0)]
    cur = out[0][-1]
    while rem:
        d = [min(np.linalg.norm(cur - p[0]), np.linalg.norm(cur - p[-1]))
             for p in rem]
        p = rem.pop(int(np.argmin(d)))
        if np.linalg.norm(cur - p[-1]) < np.linalg.norm(cur - p[0]):
            p = p[::-1]
        out.append(p)
        cur = p[-1]
    return out


def to_steps(paths, w, h):
    """
    px 좌표 -> 기계 스텝 좌표(정수).
    X_LO~X_HI / Y_LO~Y_HI 안에만 배치하고, 스텝 해상도로 반올림한 뒤
    연속 중복점을 제거해 '제자리 이동'을 없앱니다.
    """
    if C.ROTATE_90:
        if C.ROTATE_DIR.upper() == "CW":     # 이미지 위 -> 종이 오른쪽
            paths = [np.stack([h - p[:, 1], p[:, 0]], axis=1) for p in paths]
        else:                                # 이미지 위 -> 종이 왼쪽
            paths = [np.stack([p[:, 1], w - p[:, 0]], axis=1) for p in paths]
        w, h = h, w

    if C.FIT_TO_CONTENT and paths:
        allp = np.concatenate(paths)
        x0, y0 = allp[:, 0].min(), allp[:, 1].min()
        x1, y1 = allp[:, 0].max(), allp[:, 1].max()
        paths = [p - np.array([x0, y0], dtype=p.dtype) for p in paths]
        w, h = max(x1 - x0, 1.0), max(y1 - y0, 1.0)

    span_x, span_y = C.X_HI - C.X_LO, C.Y_HI - C.Y_LO
    s = min(span_x / w, span_y / h)              # px -> step 배율
    ox = C.X_LO + (span_x - w * s) / 2.0         # 안전영역 안에서 가운데 정렬
    oy = C.Y_LO + (span_y - h * s) / 2.0

    min_steps = max(2, int(C.MIN_STROKE_MM * C.STEPS_PER_MM))
    out = []
    for p in paths:
        q = p * s
        X = q[:, 0] + ox
        Y = (C.Y_LO + C.Y_HI) - (q[:, 1] + oy)   # 화면 Y-down -> 기계 Y-up
        st = np.stack([X, Y], axis=1).round().astype(int)
        st[:, 0] = np.clip(st[:, 0], C.X_LO, C.X_HI)
        st[:, 1] = np.clip(st[:, 1], C.Y_LO, C.Y_HI)

        if C.FLIP_X:
            st[:, 0] = C.X_LO + C.X_HI - st[:, 0]
        if C.FLIP_Y:
            st[:, 1] = C.Y_LO + C.Y_HI - st[:, 1]

        keep = [0] + [i for i in range(1, len(st)) if (st[i] != st[i - 1]).any()]
        st = st[keep]
        if len(st) >= 2:
            length = np.sum(np.abs(np.diff(st, axis=0)).max(axis=1))
            if length >= min_steps:
                out.append(st)
    return out, s


def estimate(paths_steps):
    """goto() 가 실제로 밟을 스텝수 그대로 계산. Returns: (스텝, 초)"""
    cx, cy, steps = C.X_LO, C.Y_LO, 0
    for p in paths_steps:
        for (tx, ty) in p:
            steps += max(abs(tx - cx), abs(ty - cy))
            cx, cy = tx, ty
    sec = steps * C.STEP_DELAY + len(paths_steps) * 2 * C.PEN_SETTLE_DELAY
    return steps, sec


# =====================================================================
# 파이프라인 + 미리보기
# =====================================================================
def process(image_path, verbose=True):
    """이미지 경로 -> (paths_steps, src_img, edge)"""
    src = cv2.imread(image_path)
    if src is None:
        raise FileNotFoundError(f"이미지를 읽을 수 없습니다: {image_path}")
    ih, iw = src.shape[:2]

    paths_px, edge = vectorize(src)
    paths_px = order_paths(paths_px)
    paths_steps, _ = to_steps(paths_px, iw, ih)

    if verbose:
        n_pt = sum(len(p) for p in paths_steps)
        steps, sec = estimate(paths_steps)
        print(f"  이미지 : {os.path.basename(image_path)}  ({iw} x {ih} px)")
        print(f"  획 {len(paths_steps)}개 / 점 {n_pt:,}개 / {steps:,}스텝")
        print(f"  예상   : {sec/60:.1f}분 "
              f"(드로잉 {steps*C.STEP_DELAY/60:.1f}분 + "
              f"펜 {len(paths_steps)*2*C.PEN_SETTLE_DELAY/60:.1f}분)")
    return paths_steps, src, edge


def save_preview(paths_steps, src_img, edge, name=None):
    """
    3분할 PNG 저장. 세 번째 그림이 종이에 나올 모양 그대로입니다.
    Returns: 저장 경로
    """
    os.makedirs(C.PREVIEW_DIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"_{name}" if name else ""
    path = os.path.join(C.PREVIEW_DIR, f"preview_{stamp}{tag}.png")

    fig, axs = plt.subplots(1, 3, figsize=(16, 5))
    axs[0].imshow(cv2.cvtColor(src_img, cv2.COLOR_BGR2RGB))
    axs[0].set_title("source")
    axs[1].imshow(edge, cmap="gray")
    axs[1].set_title(f"canny {C.CANNY_LO}/{C.CANNY_HI}")
    for a in axs[:2]:
        a.axis("off")

    for p in paths_steps:
        axs[2].plot(p[:, 0], p[:, 1], "k-", lw=1.0)
    axs[2].add_patch(plt.Rectangle((C.X_LO, C.Y_LO),
                                   C.X_HI - C.X_LO, C.Y_HI - C.Y_LO,
                                   fill=False, ls="--", lw=0.8, ec="tab:red"))
    axs[2].set_xlim(0, C.X_MAX_STEPS)
    axs[2].set_ylim(0, C.Y_MAX_STEPS)
    axs[2].set_aspect("equal")
    axs[2].set_title(f"what the plotter draws ({len(paths_steps)} strokes)\n"
                     f"red dashed = safe area, margin {C.MARGIN_STEPS} steps")
    axs[2].set_xlabel("X steps")
    axs[2].set_ylabel("Y steps")

    plt.tight_layout()
    fig.savefig(path, dpi=110)
    fig.savefig(os.path.join(C.PREVIEW_DIR, "latest.png"), dpi=110)
    plt.close(fig)
    return path
