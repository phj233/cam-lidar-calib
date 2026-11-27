"""生成可打印的棋盘标定板（按实际尺寸 1:1 输出，附 100 mm 校验尺）。

打印要求：**必须选"实际大小 / 100%"，绝不能选"适应页面"**。
打好后用卡尺/直尺量一下图上的 100 mm 校验尺——误差 >0.5 mm 就得重新打印，
否则内参的尺度会整体偏，外参跟着偏。

    python -m calib board --cols 8 --rows 5 --square-mm 50 --paper A3
    python -m calib board --cols 8 --rows 6 --square-mm 65 --paper A2
"""
from __future__ import annotations

import argparse
import os

import cv2
import numpy as np

from ..common.config import ROOT

# 纸张（mm），(短边, 长边)
PAPERS = {"A4": (210, 297), "A3": (297, 420), "A2": (420, 594), "A1": (594, 841)}
MM_PER_INCH = 25.4


def make_board(cols: int, rows: int, square_mm: float, paper: str, dpi: int,
               margin_mm: float = 8.0, label_h_mm: float = 15.0) -> np.ndarray:
    short, long = PAPERS[paper.upper()]
    board_w = cols * square_mm
    board_h = rows * square_mm

    # 边距按 8 -> 5 -> 3 -> 0 mm 自动收缩（打印机本身有 3~5mm 不可打印区）
    chosen = None
    for m in (margin_mm, 5.0, 3.0, 0.0):
        need_w = board_w + 2 * m
        need_h = board_h + 2 * m + label_h_mm
        if need_w <= long and need_h <= short:
            chosen = (m, long, short, "landscape")
            break
        if need_w <= short and need_h <= long:
            chosen = (m, short, long, "portrait")
            break
    if chosen is None:
        raise SystemExit(
            f"{paper} 放不下 {board_w:.0f}x{board_h:.0f}mm 的板"
            f"（版面最宽 {long}mm、最高 {long}mm）。换大一号纸或减小格距。")
    margin_mm, page_w, page_h, orient = chosen

    px = lambda mm: int(round(mm / MM_PER_INCH * dpi))
    W, H = px(page_w), px(page_h)
    img = np.full((H, W), 255, np.uint8)

    x0 = (W - px(board_w)) // 2
    y0 = (H - px(board_h) - px(label_h_mm)) // 2
    sq = px(square_mm)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[y0 + r * sq: y0 + (r + 1) * sq, x0 + c * sq: x0 + (c + 1) * sq] = 0

    # 板外沿细框（便于贴板时对齐裁切）
    cv2.rectangle(img, (x0 - 2, y0 - 2), (x0 + px(board_w) + 1, y0 + px(board_h) + 1), 0, 1)

    # 100 mm 校验尺
    yb = y0 + px(board_h) + px(6)
    xb = x0
    cv2.line(img, (xb, yb), (xb + px(100), yb), 0, max(2, px(0.4)))
    for t in (0, 100):
        cv2.line(img, (xb + px(t), yb - px(2)), (xb + px(t), yb + px(2)), 0, max(2, px(0.4)))
    cv2.putText(img, "100 mm", (xb + px(104), yb + px(2)),
                cv2.FONT_HERSHEY_SIMPLEX, px(3.5) / 25.0, 0, max(1, px(0.5)), cv2.LINE_AA)

    # ASCII 标签（避免字体缺字）
    label = (f"{cols}x{rows} squares, {square_mm:g} mm  |  board "
             f"{board_w:g}x{board_h:g} mm  |  {paper.upper()} {orient}  |  PRINT AT 100%")
    cv2.putText(img, label, (xb, yb + px(10)),
                cv2.FONT_HERSHEY_SIMPLEX, px(3.2) / 25.0, 0, max(1, px(0.4)), cv2.LINE_AA)

    # 内角点数提示（供 findChessboardCornersSB 用）
    cv2.putText(img, f"inner corners: {cols-1} x {rows-1}", (xb, yb + px(15)),
                cv2.FONT_HERSHEY_SIMPLEX, px(2.8) / 25.0, 0, max(1, px(0.4)), cv2.LINE_AA)

    return img


def main() -> None:
    ap = argparse.ArgumentParser(description="生成 1:1 可打印棋盘标定板")
    ap.add_argument("--cols", type=int, default=8, help="列方向方格数")
    ap.add_argument("--rows", type=int, default=5, help="行方向方格数")
    ap.add_argument("--square-mm", type=float, default=50.0)
    ap.add_argument("--paper", default="A3", choices=sorted(PAPERS))
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    img = make_board(args.cols, args.rows, args.square_mm, args.paper, args.dpi)
    out = args.out or str(
        ROOT / "data" / "board"
        / f"checker_{args.cols}x{args.rows}_{args.square_mm:g}mm_{args.paper.upper()}_{args.dpi}dpi.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    cv2.imwrite(out, img)
    h, w = int(img.shape[0]), int(img.shape[1])
    w_mm = float(w) / float(args.dpi) * MM_PER_INCH
    h_mm = float(h) / float(args.dpi) * MM_PER_INCH
    print(f"已生成: {out}")
    print(f"  像素: {w}x{h} @ {args.dpi} dpi  ->  {w_mm:.1f} x {h_mm:.1f} mm")
    print(f"  板面: {args.cols*args.square_mm:.0f} x {args.rows*args.square_mm:.0f} mm，"
          f"格距 {args.square_mm:g} mm")
    print(f"  内角点: {args.cols-1} x {args.rows-1}")
    print("  打印务必选『实际大小/100%』，并量一下图上的 100 mm 校验尺。")


if __name__ == "__main__":
    main()
