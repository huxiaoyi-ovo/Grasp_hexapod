#!/usr/bin/env python3
"""舵机在环仿真输出分析：按段统计推进比、守卫截断、抬腿和足端下弓。

推进比 = 支撑腿刚体位移最小二乘累加 / 指令位移。支撑腿口径：
  push     舵机实际位置，几何接触（足端不高于最低 3 足均值 + 1 mm）——主口径；
  push_cmd 控制器目标，规划支撑状态 st0..st5（交接和未起步时 6 腿全算）= 规划上限；
  legacy 旧口径：高度排序最低 3 腿与其余高差 > 3 mm 才取 3 腿，否则 6 腿。
         贴地低飞的摆动腿会被当成支撑，系统性低估推进（理想前进 0.1 只有 89%）。
dip_cmd：规划摆动腿足端相对同帧规划支撑腿平均高度的最低值，负数 = 规划轨迹低于地面（擦地）。
用法：python3 analyze.py out.csv [...]
"""
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'scripts'))
from kinematics import GraspKinematic  # noqa: E402

K = GraspKinematic()
SEG_NAMES = ["静止", "前进 0.10", "停", "前进 0.20", "停", "右移 0.10", "停", "右移 0.20", "停",
             "右前 0.20", "停", "偏航+ 0.48", "停", "偏航+ 0.95", "停", "后退 0.20", "停",
             "前进+偏航", "停"]


def load(fn):
    with open(fn) as f:
        head = next(csv.reader(f))
    a = np.genfromtxt(fn, delimiter=',', skip_header=1)
    col = {h: i for i, h in enumerate(head)}
    return a, col


def feet(Q):
    return np.array([K.forward_base(q.reshape(6, 3)) for q in Q])


def body_motion(F, masks):
    tot = np.zeros(3)
    for k in range(1, len(F)):
        st = np.where(masks[k])[0]
        rows, rhs = [], []
        for i in st:
            px, py = F[k, i, 0], F[k, i, 1]
            dx, dy = F[k, i, :2] - F[k - 1, i, :2]
            rows += [[-1, 0, py], [0, -1, -px]]
            rhs += [dx, dy]
        tot += np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)[0]
    return tot


def contact_masks(F, tol=0.001):
    """几何接触：足端高度不超过最低 3 足均值 + tol 的腿算支撑（至少 3 条）。"""
    m = np.zeros(F.shape[:2], bool)
    for k in range(len(F)):
        z = F[k, :, 2]
        ref = np.sort(z)[:3].mean()
        m[k] = z <= ref + tol
        if m[k].sum() < 3:
            m[k, np.argsort(z)[:3]] = True
    return m


def legacy_masks(F):
    m = np.zeros(F.shape[:2], bool)
    for k in range(len(F)):
        z = F[k, :, 2]
        if np.sort(z)[3] - np.sort(z)[2] > 0.003:
            m[k, np.argsort(z)[:3]] = True
        else:
            m[k] = True
    return m


def dip_mm(F, masks):
    worst = 0.0
    for k in range(len(F)):
        sw = ~masks[k]
        if not sw.any() or not masks[k].any():
            continue
        ground = F[k, masks[k], 2].mean()
        worst = min(worst, (F[k, sw, 2] - ground).min())
    return worst * 1000


def run(fn, show=True):
    a, c = load(fn)
    t = a[:, c['t']]
    seg = a[:, c['seg']].astype(int)
    D = a[:, c['d0']:c['d0'] + 18]
    P = a[:, c['p0']:c['p0'] + 18]
    has_st = 'st0' in c
    ST = a[:, c['st0']:c['st0'] + 6] > 0.5 if has_st else None
    res = {}
    for s in sorted(set(seg)):
        name = SEG_NAMES[s]
        if name in ('静止', '停'):
            continue
        idx = np.where(seg == s)[0]
        w = idx[(t[idx] >= t[idx[0]] + 1.5) & (t[idx] <= t[idx[-1]] - 0.2)]
        right, fwd, yaw = a[idx[0], c['right']], a[idx[0], c['fwd']], a[idx[0], c['yaw']]
        dur = t[w[-1]] - t[w[0]]

        has_tr = abs(right) + abs(fwd) > 1e-6
        has_yaw = abs(yaw) > 1e-6

        def ratio(F, m):
            """主列：有平移指令取平移比，纯偏航取偏航比（与旧口径一致）。"""
            d = body_motion(F, m)
            if not has_tr:
                return 100 * d[2] / (yaw * dur)
            v = np.array([right, fwd])
            return 100 * (d[:2] @ v) / (v @ v) / dur

        def yaw_ratio(F, m):
            """偏航比：实际 yaw 变化 / (wz * 时长)；无偏航指令为 nan。"""
            if not has_yaw:
                return np.nan
            return 100 * body_motion(F, m)[2] / (yaw * dur)

        Fp, Fd = feet(P[w]), feet(D[w])
        r = dict(
            push=ratio(Fp, contact_masks(Fp)),
            push_yaw=yaw_ratio(Fp, contact_masks(Fp)),
            push_cmd=ratio(Fd, ST[w]) if has_st else np.nan,
            push_legacy=ratio(Fp, legacy_masks(Fp)),
            env=100 * np.mean(a[w, c['env']] > 0),
            clip=100 * np.mean(a[w, c['clip']] > 0),
            lift=np.percentile(Fp[:, :, 2].max(0) - Fp[:, :, 2].min(0), 50) * 1000,
            dip_cmd=dip_mm(Fd, ST[w]) if has_st else np.nan,
            terr=np.degrees(np.percentile(a[w, c['terr']], 99)))
        res[name] = r
    if show:
        print('%-10s %6s %6s %6s %6s %6s %7s %7s %7s' % (
            '段', '推进%', '规划%', '旧口径', '包络%', '抬腿mm', '规划下弓', '误差p99°', '偏航%'))
        for n, r in res.items():
            print('%-10s %6.1f %6.1f %6.1f %6.0f %6.1f %7.2f %7.1f %7s' % (
                n, r['push'], r['push_cmd'], r['push_legacy'], r['env'], r['lift'],
                r['dip_cmd'], r['terr'],
                '—' if np.isnan(r['push_yaw']) else '%.1f' % r['push_yaw']))
    return res


if __name__ == '__main__':
    for fn in sys.argv[1:]:
        print('==', fn)
        run(fn)
