"""无硬件自测：合成数据 -> 求解 -> 与真值比对 -> 噪声敏感性 -> 退化用例。

    python -m calib test-solver
"""
from __future__ import annotations

import sys

import numpy as np

from ..extrinsic import synth
from ..extrinsic.solve import BoardObs, solve


def compare(T: np.ndarray, T_gt: np.ndarray) -> tuple[float, float]:
    from ..common.geometry import T_delta_stats
    return T_delta_stats(T_gt, T)


def run_case(n_poses=12, seed=1, range_sigma=0.015, verbose=False):
    T_gt = synth.gt_transform()
    obs, K, meta = synth.make_dataset(T_gt, n_poses=n_poses, seed=seed,
                                      range_sigma=range_sigma)
    res = solve(obs)
    rot, trans = compare(res["T"], T_gt)
    if verbose:
        print(res["report"])
        print(f"\n真值 vs 求解: 旋转误差 {rot:.3f}° | 平移误差 {trans:.2f} cm")
    return res, rot, trans, obs, T_gt


def leave_out(obs, T_gt, hold=3):
    """留出法：用其余位姿标定，再看留出位姿的残差。"""
    fit, test = obs[:-hold], obs[-hold:]
    res = solve(fit)
    T = res["T"]
    errs = []
    for o in test:
        p_cam = o.lid_pts @ T[:3, :3].T + T[:3, 3]
        r = p_cam @ o.n_cam + o.d_cam
        errs.append(np.percentile(np.abs(r), 95))
    rot, trans = compare(T, T_gt)
    return rot, trans, float(np.mean(errs) * 100)


def main() -> int:
    print("=" * 72)
    print("用例 1 · 标称条件（12 位姿，雷达噪声 1.5 cm，像素噪声 0.2 px）")
    print("=" * 72)
    res, rot, trans, obs, T_gt = run_case(verbose=True)

    print()
    print("=" * 72)
    print("用例 2 · 噪声敏感性（其余条件不变）")
    print("=" * 72)
    print(f"{'雷达测距 sigma':>16} | {'旋转误差(deg)':>13} | {'平移误差(cm)':>12} | {'RMS(cm)':>8}")
    print("-" * 60)
    table = []
    for sigma in (0.005, 0.010, 0.015, 0.030, 0.050):
        r, ro, tr, _, _ = run_case(range_sigma=sigma, verbose=False)
        table.append((sigma, ro, tr, r["rms_m"] * 100))
        print(f"{sigma*100:13.1f} cm | {ro:13.3f} | {tr:12.2f} | {r['rms_m']*100:8.2f}")

    print()
    print("=" * 72)
    print("用例 3 · 留出法（12 位姿里留最后 3 个不参与标定）")
    print("=" * 72)
    rot_lo, trans_lo, p95_lo = leave_out(obs, T_gt)
    print(f"标定结果 vs 真值: 旋转 {rot_lo:.3f}° | 平移 {trans_lo:.2f} cm")
    print(f"留出位姿上的 P95 点到面残差: {p95_lo:.2f} cm")

    print()
    print("=" * 72)
    print("用例 4 · 退化场景")
    print("=" * 72)
    # 4a：法向完全相同（秩 1）——真正不可观测，必须拒绝
    try:
        obs_bad, _, _ = synth.make_dataset(T_gt, n_poses=8, seed=2, parallel_normals=True)
        solve(obs_bad)
        print("4a ❌ 未检测到退化，可观测性检查失效")
        ok4 = False
    except ValueError as e:
        print(f"4a ✅ 已正确拒绝（秩 1）: {e}")
        ok4 = True

    # 4b：只绕一个轴摆（秩 2）——可以算，但必须明确报出弱约束方向
    try:
        obs_weak, _, _ = synth.make_dataset(T_gt, n_poses=10, seed=4, one_axis=True)
        r_weak = solve(obs_weak)
        w = r_weak["weak"]
        if w["degenerate"]:
            print(f"4b ✅ 秩 2 已识别：弱约束方向 {w['weak_dir_cam']}，"
                  f"奇异值比 {w['sigma_ratio']:.3f}（结果已标注不可用）")
            ok4b = True
        else:
            print(f"4b ⚠ 未识别出秩 2（奇异值比 {w['sigma_ratio']:.3f}）")
            ok4b = False
    except ValueError as e:
        print(f"4b ⚠ 秩 2 被直接拒绝（策略上可接受，但现在设计是允许并告警）: {e}")
        ok4b = True
    ok4 = ok4 and ok4b

    print()
    print("=" * 72)
    print("用例 5 · 位姿数量 vs 精度（噪声固定 1.5 cm，3 个随机种子取均值）")
    print("=" * 72)
    print(f"{'位姿数':>6} | {'旋转误差(deg)':>13} | {'平移误差(cm)':>12}")
    print("-" * 42)
    pose_table = []
    for n in (6, 9, 12, 18, 24):
        ros, trs = [], []
        for seed in (1, 2, 3):
            try:
                r, ro, tr, _, _ = run_case(n_poses=n, seed=seed, verbose=False)
            except RuntimeError:
                continue
            ros.append(ro)
            trs.append(tr)
        if ros:
            pose_table.append((n, float(np.mean(ros)), float(np.mean(trs))))
            print(f"{n:6d} | {np.mean(ros):13.3f} | {np.mean(trs):12.2f}")

    print()
    print("=" * 72)
    ok1 = rot < 0.50 and trans < 3.0
    ok2 = table[0][1] < table[-1][1] and table[0][3] < table[-1][3]
    ok3 = rot_lo < 0.50 and trans_lo < 4.0
    print(f"用例1 通过: {ok1}   (判据: 旋转<0.50° 且 平移<3.0 cm)")
    print(f"用例2 通过: {ok2}   (判据: 噪声越大误差越大)")
    print(f"用例3 通过: {ok3}   (判据: 留出旋转<0.50° 且 平移<4.0 cm)")
    print(f"用例4 通过: {ok4}")
    return 0 if (ok1 and ok2 and ok3 and ok4) else 1


if __name__ == "__main__":
    sys.exit(main())
