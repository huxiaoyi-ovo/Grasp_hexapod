"""Joint tracking and timing statistics for offline motion diagnostics."""
import numpy as np

LEGS = ["lb", "lf", "lm", "rb", "rf", "rm"]  # 与控制器腿序一致
JOINTS = ["thigh", "knee", "ankle"]
CONTROL_DT = 1.0 / 30.0
STEP_LIMIT = 4.0 * CONTROL_DT          # control.cpp：单帧关节增量限幅（相对反馈 q_cur）
STEP_TOL = 0.004                       # ≈ 舵机一个脉冲 0.24°，用于判定"顶到限幅"
THIGH_LO = dict(zip(LEGS, [-1.047065850398866, -1.571, -0.698, -1.571, -1.047065850398866, -0.698]))
THIGH_HI = dict(zip(LEGS, [1.571, 1.047065850398866, 0.698, 1.047065850398866, 1.571, 0.698]))
KNEE_ANKLE_LIM = 2.094                 # types.h jointLower/Upper；也等于舵机 0–1000 脉冲的端点
LIMIT_TOL = 0.003
JUMP_RAD = 2 * STEP_LIMIT + 0.01   # 两帧目标差的上限约 2×单帧限幅（各自相对反馈），超过才算突变
GAP_S = 0.050                # 反馈/目标间隔超过 1.5 个周期算缺帧
GUARD = None                 # None = 旧限幅；否则 dict(rate_limit=, envelope=)


def clip_mask(qd, fb, prev_qd):
    """顶到限幅的帧：旧＝相对反馈 4 rad/s；守卫＝相对上一帧目标 rate_limit，或相对反馈顶到包络。"""
    if GUARD is None:
        return np.nan_to_num(np.abs(qd - fb)) >= STEP_LIMIT - STEP_TOL
    rate = np.nan_to_num(np.abs(qd - prev_qd)) >= GUARD["rate_limit"] * CONTROL_DT - STEP_TOL
    env = np.nan_to_num(np.abs(qd - fb)) >= GUARD["envelope"] - STEP_TOL
    return rate | env


def held(tc, xc, t):
    """阶梯量：t 时刻生效的是 t 之前最后一帧。"""
    i = np.searchsorted(tc, t, side="right") - 1
    out = xc[np.clip(i, 0, None)].astype(float)
    out[i < 0] = np.nan
    return out


def pct(x, q):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.percentile(x, q)) if x.size else float("nan")


def nanmax(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(x.max()) if x.size else float("nan")


def interval_stats(t):
    if len(t) < 3:
        return None
    d = np.diff(np.sort(t))
    span = t.max() - t.min()
    return dict(n=int(len(t)), rate_hz=float((len(t) - 1) / span) if span > 0 else float("nan"),
                median_ms=float(np.median(d) * 1e3), p99_ms=pct(d * 1e3, 99), max_ms=float(d.max() * 1e3),
                gaps=int(np.sum(d > GAP_S)), gap_frac=float(np.mean(d > GAP_S)))


def joint_limits(leg, j):
    if j == 0:
        return THIGH_LO[leg], THIGH_HI[leg]
    return -KNEE_ANKLE_LIM, KNEE_ANKLE_LIM


def lag_search(td, qd, tp, qp, max_lag=0.30):
    """目标(ZOH) 与反馈(线性插值) 在同一 5 ms 网格上的速度互相关，返回 (延迟 s, 相关系数)。运动太小返回 nan。"""
    t0, t1 = max(td[0], tp[0]), min(td[-1], tp[-1])
    if len(td) < 30 or len(tp) < 30 or t1 - t0 < 1.5:
        return float("nan"), float("nan")
    g = np.arange(t0, t1, 0.005)
    vc = np.gradient(np.interp(g, td, qd), g)   # 舵机 33 ms 插补，目标按线性插值更接近实际指令
    vp = np.gradient(np.interp(g, tp, qp), g)
    k_win = 7                                     # 35 ms 平滑，压掉 ZOH 台阶
    ker = np.ones(k_win) / k_win
    vc, vp = np.convolve(vc, ker, "same"), np.convolve(vp, ker, "same")
    if np.std(vc) < 0.05 or np.std(vp) < 0.02:
        return float("nan"), float("nan")
    best, lag = -np.inf, float("nan")
    for k in range(0, int(max_lag / 0.005) + 1):
        a, b = vc[:len(vc) - k], vp[k:]
        r = np.dot(a - a.mean(), b - b.mean()) / (np.std(a) * np.std(b) * len(a) + 1e-12)
        if r > best:
            best, lag = r, k * 0.005
    if best < 0.4:
        return float("nan"), float(best)
    return lag, float(best)


def joint_metrics(data, leg, j, t0, t1, lag_fixed=None):
    """时间窗 [t0, t1) 内一个关节的指标。lag_fixed 给出时用它扣延迟（短段自己估不准）。"""
    D, P = data["des"][leg], data["pos"][leg]
    md = (D[:, 0] >= t0) & (D[:, 0] < t1) if len(D) else np.zeros(0, bool)
    mp = (P[:, 0] >= t0) & (P[:, 0] < t1) if len(P) else np.zeros(0, bool)
    if md.sum() < 5 or mp.sum() < 5:
        return None
    td, pw, qd = D[md, 0], D[md, 1], D[md, 2 + j]
    tp, qp = P[mp, 0], P[mp, 2 + j]
    lo, hi = joint_limits(leg, j)
    on = pw > 0.5
    # 单帧限幅：目标相对"发布前最后收到的反馈"的步长（控制器 q_cur 的近似）
    fb_at = held(P[:, 0], P[:, 2 + j], td)     # 舵机读完时刻对齐（录包接收顺序可能乱）
    step = np.abs(qd - fb_at)
    prev_all = np.r_[np.nan, D[:-1, 2 + j]]
    clip = clip_mask(qd, fb_at, prev_all[md]) & on & np.isfinite(step)
    at_limit = ((qd <= lo + LIMIT_TOL) | (qd >= hi - LIMIT_TOL)) & on
    # 指令速度：真实帧间隔；跳过缺帧
    dtd = np.diff(td)
    okd = (dtd > 0.015) & (dtd < 0.05)
    vcmd = np.diff(qd)[okd] / dtd[okd]
    # 实测速度：跨 2 帧差分（压量化噪声），只用 45–90 ms 的跨度
    vfb = np.array([])
    if len(tp) > 3:
        span = tp[2:] - tp[:-2]
        okp = (span > 0.045) & (span < 0.09)
        vfb = (qp[2:] - qp[:-2])[okp] / span[okp]
    lag, corr = lag_search(td, qd, tp, qp) if lag_fixed is None else (lag_fixed, float("nan"))
    c_at = held(td, qd, tp)
    good = np.isfinite(c_at)
    e = qp[good] - c_at[good]
    e_lag = np.array([])
    if np.isfinite(lag):
        sel = (tp >= max(t0, td[0]) + lag) & (tp <= td[-1] + lag)
        e_lag = qp[sel] - np.interp(tp[sel] - lag, td, qd)
    return dict(
        n_des=int(md.sum()), n_fb=int(mp.sum()),
        clip_frac=float(clip.mean()) if len(clip) else 0.0, clip_n=int(clip.sum()),
        limit_frac=float(at_limit.mean()) if len(at_limit) else 0.0,
        jumps=int(np.sum((np.abs(np.diff(qd)) > JUMP_RAD) & okd & on[:-1] & on[1:])),
        vcmd_p95=pct(np.abs(vcmd), 95), vcmd_max=nanmax(np.abs(vcmd)),
        vfb_p95=pct(np.abs(vfb), 95), vfb_max=nanmax(np.abs(vfb)),
        lag_ms=lag * 1e3 if np.isfinite(lag) else float("nan"), corr=corr,
        err_mean_deg=float(np.degrees(np.mean(e))) if e.size else float("nan"),
        err_rms_deg=float(np.degrees(np.sqrt(np.mean(e ** 2)))) if e.size else float("nan"),
        errlag_rms_deg=float(np.degrees(np.sqrt(np.mean(e_lag ** 2)))) if e_lag.size else float("nan"),
        errlag_p95_deg=float(np.degrees(pct(np.abs(e_lag), 95))) if e_lag.size else float("nan"),
        power_off_frames=int((~on).sum()),
        _elag=e_lag, _e=e, _vcmd=vcmd, _vfb=vfb,
    )


def scrub_nan(o):
    """递归把 NaN/inf 转 None，numpy 标量/数组转原生类型，保证 json 严格合法。"""
    if isinstance(o, dict):
        return {k: scrub_nan(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [scrub_nan(v) for v in o]
    if hasattr(o, "tolist") and not isinstance(o, (str, bytes)):
        return scrub_nan(o.tolist())
    if isinstance(o, float):
        return o if np.isfinite(o) else None
    return o
