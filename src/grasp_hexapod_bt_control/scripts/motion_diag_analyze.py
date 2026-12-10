#!/usr/bin/env python3
"""实机运动诊断：分析 motion_diag.py 录下的 rosbag（也可单独运行）。

用法（先 source 工作空间）：
    rosrun grasp_hexapod_bt_control motion_diag_analyze.py ~/motion_diag/20261208_150000
    rosrun grasp_hexapod_bt_control motion_diag_analyze.py noload.bag load.bag --no-plots

输入可以是会话目录（自动找 noload.bag / load.bag）或若干 .bag 文件。
输出在会话目录的 report/ 下：summary.md（中文报告）、summary.json、图。

看什么、怎么判断（阈值见 RULES 附近的常量）：
- 时序：舵机节点实际频率、读失败的舵机 ID、反馈缺帧、控制帧率。频率不够 = 通信侧问题。
- 截断：控制器每帧最多走 4 rad/s × 1/30 s = 0.133 rad（相对最新反馈）；关节限位。
  顶到单帧限幅的帧多 = 目标走得比舵机快，控制器在截断（算法侧，舵机慢会放大）。
- 跟踪：目标→反馈的延迟、扣掉延迟后的误差、指令/实测关节角速度。
  延迟大但扣延迟后误差小 = 舵机响应慢；扣延迟后误差也大且实测速度上不去 = 舵机速度/力矩不够。
- 负载对比：同一指令下空载与落地的差别，区分"舵机本身"与"负载导致"。
- 推进：机身实际位移/指令位移（%）。足端用 GraspKinematic.forward_base 由关节角算出，几何接触（足端不高于
  最低 3 足均值 + 1 mm）的腿按刚体最小二乘累加位移；"实测"用反馈角，"目标"用控制器目标角。
  与 grasp_hexapod_control/bench/servo_loop 的推进比同口径，可与舵机在环仿真直接对照。
- 机身：IMU 偏航角速度与指令比（落地时看打滑）、横滚/俯仰晃动。
截断检测按录包时间对齐最新反馈，属于近似（个别帧可能错配到前后一帧）。
"""
import argparse
import json
import math
import os
import re
import sys
from collections import Counter, OrderedDict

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

# 判定阈值
SERVO_HZ_MIN = 27.0          # 名义 30 Hz 的 90%
GAP_S = 0.050                # 反馈/目标间隔超过 1.5 个周期算缺帧
GAP_FRAC_WARN = 0.01
CLIP_FRAC_WARN = 0.05        # 运动段有 >5% 的帧顶到单帧限幅
LAG_WARN_MS = 130.0          # 正常约 60–100 ms：等下一圈 0–33 + 插补 33 + 舵机响应 + 读回
ERR_WARN_DEG = 3.0           # 扣延迟后 p95 误差
DROOP_WARN_DEG = 2.0         # 静止时平均误差（下垂）
SPEED_RATIO_WARN = 0.8       # 实测关节速度 p95 / 指令速度 p95
YAW_RATIO_WARN = 0.7         # 落地原地转：IMU 偏航角速度 / 指令
SWING_PLAN = 3.0             # approach_mode swing_joint_speed_limit（摆动规划关节速度上限）
# 行走跟踪守卫（control.h WalkTrackingGuard，bt 参数 ~walk_tracking_guard）。开启时单帧限幅
# 改为相对上一帧目标（rate_limit），另有相对反馈的硬包络 envelope；由 analyze_bag 按包设置。
GUARD = None                 # None = 旧限幅；否则 dict(rate_limit=, envelope=)


def guard_from_session(bag_path, data):
    """读同目录 preflight.json 的 bt 参数；缺参数时按数据推断（旧限幅下 |目标−反馈| 不会超过 0.134 rad）。"""
    params = {}
    try:
        with open(os.path.join(os.path.dirname(bag_path), "preflight.json")) as f:
            params = json.load(f).get("params", {}).get("/grasp_hexapod_bt_control", {}) or {}
    except (OSError, ValueError):
        pass
    cfg = dict(rate_limit=float(params.get("walk_guard_rate_limit", 4.0)),
               envelope=float(params.get("walk_guard_envelope", 0.40)))
    if "walk_tracking_guard" in params:
        return cfg if params["walk_tracking_guard"] else None
    over = total = 0
    for l in LEGS:
        D, P = data["des"][l], data["pos"][l]
        if len(D) < 10 or len(P) < 10:
            continue
        on = D[:, 1] > 0.5
        for j in range(3):
            d = np.abs(D[:, 2 + j] - held(P[:, 0], P[:, 2 + j], D[:, 0]))[on]
            d = d[np.isfinite(d)]
            over += int((d > STEP_LIMIT + 0.03).sum()); total += d.size
    return cfg if total and over / total > 0.01 else None


def clip_mask(qd, fb, prev_qd):
    """顶到限幅的帧：旧＝相对反馈 4 rad/s；守卫＝相对上一帧目标 rate_limit，或相对反馈顶到包络。"""
    if GUARD is None:
        return np.nan_to_num(np.abs(qd - fb)) >= STEP_LIMIT - STEP_TOL
    rate = np.nan_to_num(np.abs(qd - prev_qd)) >= GUARD["rate_limit"] * CONTROL_DT - STEP_TOL
    env = np.nan_to_num(np.abs(qd - fb)) >= GUARD["envelope"] - STEP_TOL
    return rate | env

SERVO_RE = re.compile(r"Servo timing: side=(\w+) actual_hz=([\d.]+) max_loop_ms=([\d.]+) "
                      r"overruns=(\d+) retries=(\S+) failures=(\S+)")
TICK_RE = re.compile(r"control tick: n=(\d+) mean=([\d.]+)ms max=([\d.]+)ms")
VOLT_RE = re.compile(r"(\w+)\(ID(\d+)\)=([\d.]+)V")
LEVEL = {1: "DEBUG", 2: "INFO", 4: "WARN", 8: "ERROR", 16: "FATAL"}


# --------------------------------------------------------------------------
# 读包
# --------------------------------------------------------------------------
def load_bag(path):
    import rosbag
    des = {l: [] for l in LEGS}
    pos = {l: [] for l in LEGS}
    cmd, markers, modes, logs, imu, joy = [], [], [], [], [], []
    with rosbag.Bag(path) as bag:
        for topic, msg, t in bag.read_messages():
            tr = t.to_sec()
            name = topic.lstrip("/")
            if name.endswith("_des") and name[:-4] in des:
                d = list(msg.data)
                if len(d) >= 4:
                    des[name[:-4]].append([tr, d[0], d[1], d[2], d[3]])
            elif name.endswith("_pos") and name[:-4] in pos:
                if len(msg.position) >= 3:
                    st = msg.header.stamp.to_sec() or tr
                    pos[name[:-4]].append([st, tr] + list(msg.position[:3]))
            elif name == "cmd_vel":
                cmd.append([tr, msg.linear.x, msg.linear.y, msg.angular.z])
            elif name == "motion_diag/segment":
                try:
                    markers.append((tr, json.loads(msg.data)))
                except ValueError:
                    pass
            elif name.endswith("mode_status"):
                modes.append((tr, msg.mode, msg.status, msg.run, msg.message))
            elif name in ("rosout_agg", "rosout"):
                logs.append((msg.header.stamp.to_sec() or tr, msg.name, int(msg.level), msg.msg))
            elif name.endswith("imu"):
                g, a, q = msg.angular_velocity, msg.linear_acceleration, msg.orientation
                imu.append([msg.header.stamp.to_sec() or tr, g.x, g.y, g.z, a.x, a.y, a.z, q.x, q.y, q.z, q.w])
            elif name == "joy":
                ax = max([abs(v) for v in msg.axes] or [0.0])
                joy.append([tr, ax, float(any(msg.buttons))])
    arr = lambda v, w: np.array(v, dtype=float) if v else np.zeros((0, w))
    return dict(path=path,
                des={l: arr(des[l], 5) for l in LEGS},
                pos={l: arr(pos[l], 5) for l in LEGS},
                cmd=arr(cmd, 4), markers=sorted(markers, key=lambda m: m[0]),
                modes=modes, logs=sorted(logs, key=lambda x: x[0]), imu=arr(imu, 11), joy=arr(joy, 3))


def load_meta(bag_path):
    meta_path = os.path.splitext(bag_path)[0] + "_meta.json"
    if os.path.exists(meta_path):
        with open(meta_path) as f:
            return json.load(f)
    return {}


# --------------------------------------------------------------------------
# 工具
# --------------------------------------------------------------------------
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


def segments_from_markers(markers, t_end):
    segs = []
    for k, (t, m) in enumerate(markers):
        t1 = markers[k + 1][0] if k + 1 < len(markers) else t_end
        if m.get("kind") in ("end", "abort"):
            continue
        segs.append(dict(m, t0=t, t1=t1))
    return segs


# --------------------------------------------------------------------------
# 单关节
# --------------------------------------------------------------------------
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


# --------------------------------------------------------------------------
# 整包
# --------------------------------------------------------------------------
def parse_logs(logs):
    servo = {}
    ticks, volts = [], {}
    events = Counter()
    first_seen = {}
    for t, node, level, text in logs:
        m = SERVO_RE.search(text)
        if m:
            side = m.group(1)
            s = servo.setdefault(side, dict(t=[], hz=[], max_loop_ms=[], overruns=[],
                                            retries=Counter(), failures=Counter()))
            s["t"].append(t)
            s["hz"].append(float(m.group(2)))
            s["max_loop_ms"].append(float(m.group(3)))
            s["overruns"].append(int(m.group(4)))
            for key, grp in (("retries", 5), ("failures", 6)):
                if m.group(grp) != "none":
                    for item in m.group(grp).split(","):
                        if "=" in item:
                            sid, cnt = item.split("=", 1)
                            s[key][sid.strip()] += int(cnt)
            continue
        m = TICK_RE.search(text)
        if m:
            ticks.append((t, int(m.group(1)), float(m.group(2)), float(m.group(3))))
            continue
        if "Servo voltage" in text:
            for lab, sid, v in VOLT_RE.findall(text):
                volts.setdefault(f"{lab}(ID{sid})", []).append(float(v))
            continue
        if level >= 4 or any(k in text for k in ("Motion paused", "preempted", "cmd_vel lost",
                                                   "Stand initialization", "switch_mode")):
            key = (LEVEL.get(level, str(level)), node, re.sub(r"[-+]?\d+(\.\d+)?", "#", text)[:160])
            events[key] += 1
            first_seen.setdefault(key, t)
    servo_out = {}
    for side, s in servo.items():
        hz = np.array(s["hz"])
        servo_out[side] = dict(windows=len(hz), hz_median=float(np.median(hz)), hz_min=float(hz.min()),
                               max_loop_ms=float(max(s["max_loop_ms"])), overruns=int(sum(s["overruns"])),
                               retries=dict(s["retries"]), failures=dict(s["failures"]),
                               series=dict(t=s["t"], hz=s["hz"], max_loop_ms=s["max_loop_ms"]))
    volt_out = {k: dict(min=min(v), mean=float(np.mean(v))) for k, v in volts.items()}
    ev = [dict(level=k[0], node=k[1], text=k[2], count=c, first=first_seen[k]) for k, c in events.most_common(30)]
    return servo_out, ticks, volt_out, ev


def imu_segment(data, t0, t1, wz_cmd):
    I = data["imu"]
    if len(I) < 10:
        return None
    m = (I[:, 0] >= t0 + 1.0) & (I[:, 0] < t1)    # 跳过加速段
    if m.sum() < 10:
        return None
    qx, qy, qz, qw = I[m, 7], I[m, 8], I[m, 9], I[m, 10]
    roll = np.degrees(np.arctan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx ** 2 + qy ** 2)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (qw * qy - qz * qx), -1, 1)))
    gz = float(np.mean(I[m, 3]))
    acc = np.linalg.norm(I[m, 4:7], axis=1)
    return dict(gz_mean=gz, yaw_ratio=float(gz / wz_cmd) if abs(wz_cmd) > 0.05 else float("nan"),
                roll_p2p=float(np.ptp(roll)), pitch_p2p=float(np.ptp(pitch)), acc_std=float(np.std(acc)))


def analyze_bag(path):
    global GUARD
    data = load_bag(path)
    meta = load_meta(path)
    GUARD = guard_from_session(path, data)
    t_all = [x for l in LEGS for x in (data["des"][l][:, 0].tolist()[-1:] + data["pos"][l][:, 0].tolist()[-1:])]
    t_end = max(t_all) if t_all else 0.0
    segs = segments_from_markers(data["markers"], t_end)
    moving = [s for s in segs if s.get("kind") == "move"]
    walk = [s for s in segs if s.get("kind") in ("move", "rest", "still")]
    walk_t0 = min([s["t0"] for s in walk] or [0.0])
    walk_t1 = max([s["t1"] for s in walk] or [t_end])

    timing = dict(feedback={}, command={}, latency_p95_ms={})
    for l in LEGS:
        P, D = data["pos"][l], data["des"][l]
        mp = (P[:, 0] >= walk_t0) & (P[:, 0] < walk_t1) if len(P) else np.zeros(0, bool)
        md = (D[:, 0] >= walk_t0) & (D[:, 0] < walk_t1) if len(D) else np.zeros(0, bool)
        timing["feedback"][l] = interval_stats(P[mp, 0]) if mp.sum() else None
        timing["command"][l] = interval_stats(D[md, 0]) if md.sum() else None
        timing["latency_p95_ms"][l] = pct((P[mp, 1] - P[mp, 0]) * 1e3, 95) if mp.sum() else float("nan")
    servo, ticks_raw, volts, events = parse_logs(data["logs"])
    ticks = [x for x in ticks_raw if walk_t0 <= x[0] <= walk_t1] or ticks_raw
    tick_out = None
    if ticks:
        a = np.array([[x[2], x[3]] for x in ticks])
        tick_out = dict(windows=len(ticks), mean_ms=float(a[:, 0].mean()), max_ms=float(a[:, 1].max()))

    # 每个关节：延迟用整段行走估计（最稳），再按这个延迟逐段算误差
    lag_of = {}
    for l in LEGS:
        for j, jn in enumerate(JOINTS):
            D, P = data["des"][l], data["pos"][l]
            if len(D) < 30 or len(P) < 30:
                continue
            md = (D[:, 0] >= walk_t0) & (D[:, 0] < walk_t1)
            mp = (P[:, 0] >= walk_t0) & (P[:, 0] < walk_t1)
            if md.sum() > 30 and mp.sum() > 30:
                lag_of[f"{l}_{jn}"] = lag_search(D[md, 0], D[md, 2 + j], P[mp, 0], P[mp, 2 + j])

    seg_rows = []
    for s in segs:
        if s.get("kind") not in ("move", "still"):
            continue                                   # "停" 段是减速尾巴，不单独评价
        per = OrderedDict()
        for l in LEGS:
            for j, jn in enumerate(JOINTS):
                key = f"{l}_{jn}"
                lag = lag_of.get(key, (float("nan"),))[0]
                r = joint_metrics(data, l, j, s["t0"], s["t1"], lag_fixed=lag)
                if r:
                    per[key] = r
        if not per:
            continue
        worst_err = max(per.items(), key=lambda kv: np.nan_to_num(kv[1]["errlag_p95_deg"]))
        worst_clip = max(per.items(), key=lambda kv: kv[1]["clip_frac"])
        droop = max(per.items(), key=lambda kv: abs(np.nan_to_num(kv[1]["err_mean_deg"])))
        seg_rows.append(dict(
            i=s.get("i"), name=s.get("name"), group=s.get("group"), kind=s.get("kind"),
            vx=s.get("vx", 0.0), vy=s.get("vy", 0.0), wz=s.get("wz", 0.0), t0=s["t0"], t1=s["t1"],
            clip_any_frac=clip_frame_frac(data, s["t0"], s["t1"]),
            worst_clip_joint=worst_clip[0], worst_clip_frac=worst_clip[1]["clip_frac"],
            worst_err_joint=worst_err[0], worst_errlag_p95_deg=worst_err[1]["errlag_p95_deg"],
            vcmd_p95_max=max(np.nan_to_num(v["vcmd_p95"]) for v in per.values()),
            vfb_p95_max=max(np.nan_to_num(v["vfb_p95"]) for v in per.values()),
            vfb_max=max(np.nan_to_num(v["vfb_max"]) for v in per.values()),
            limit_any=sum(v["limit_frac"] > 0 for v in per.values()),
            jumps=sum(v["jumps"] for v in per.values()),
            droop_worst_deg=[droop[0], droop[1]["err_mean_deg"]] if s.get("kind") == "still" else None,
            imu=imu_segment(data, s["t0"], s["t1"], s.get("wz", 0.0)),
            **(kinematic_push(data, s) if s.get("kind") == "move" else {k: float("nan") for k in PUSH_KEYS}),
            joints=per))

    overall = OrderedDict()
    move_rows = [s for s in seg_rows if s["kind"] == "move"]
    for key, (lag, corr) in lag_of.items():
        overall[key] = pool_joint(key, move_rows, lag, corr)

    modes = []
    for t, mode, status, run, msg in data["modes"]:
        key = (mode, status, msg)
        if not modes or modes[-1]["key"] != key:
            modes.append(dict(t=t, key=key, mode=mode, status=status, message=msg))
    for m in modes:
        m.pop("key")
    lags = [v["lag_ms"] for v in overall.values() if np.isfinite(v["lag_ms"])]
    lag_med = float(np.median(lags)) if lags else float("nan")
    t_ref = walk_t0 if segs else (data["logs"][0][0] if data["logs"] else 0.0)
    return dict(bag=path, meta=meta, guard=GUARD, t_ref=t_ref, segments=seg_rows, overall=overall, timing=timing,
                servo=servo, control_tick=tick_out, voltage=volts, events=events, modes=modes,
                lag_median_ms=lag_med, v_eff=v_eff(lag_med / 1e3) if np.isfinite(lag_med) else float("nan"),
                n_markers=len(data["markers"]), imu_present=bool(len(data["imu"])),
                aborted=[m for t, m in data["markers"] if m.get("kind") == "abort"]), data


def v_eff(lag_s):
    """walk 模式六条腿都走关节覆盖：每帧步长 ≈ v·(dt+L)，被 4 rad/s·dt 限幅 → v ≤ 4/(1+L/dt)。"""
    return 4.0 / (1.0 + lag_s / CONTROL_DT)


def pool_joint(key, rows, lag=float("nan"), corr=float("nan")):
    """把若干段同一关节的结果合并（误差、速度按样本拼接）。"""
    rs = [s["joints"][key] for s in rows if key in s["joints"]]
    cat = lambda k: np.concatenate([r[k] for r in rs]) if rs else np.array([])
    elag, e_all, vcmd, vfb = cat("_elag"), cat("_e"), cat("_vcmd"), cat("_vfb")
    n = sum(r["n_des"] for r in rs)
    return dict(
        lag_ms=lag * 1e3 if np.isfinite(lag) else float("nan"), corr=corr,
        move_clip_frac=sum(r["clip_n"] for r in rs) / n if n else 0.0,
        limit_frac=max([r["limit_frac"] for r in rs] or [0.0]),
        errlag_rms_deg=float(np.degrees(np.sqrt(np.mean(elag ** 2)))) if elag.size else float("nan"),
        errlag_p95_deg=float(np.degrees(pct(np.abs(elag), 95))) if elag.size else float("nan"),
        err_rms_deg=float(np.degrees(np.sqrt(np.mean(e_all ** 2)))) if e_all.size else float("nan"),
        vcmd_p95=pct(np.abs(vcmd), 95), vcmd_max=nanmax(np.abs(vcmd)),
        vfb_p95=pct(np.abs(vfb), 95), vfb_max=nanmax(np.abs(vfb)),
        jumps=sum(r["jumps"] for r in rs))


# --------------------------------------------------------------------------
# 推进比（与 grasp_hexapod_control/bench/servo_loop/analyze.py 同口径）
# --------------------------------------------------------------------------
_KIN = None


def _get_kin():
    """首次调用时导入 GraspKinematic；失败返回 None（推进比记 NaN，不拖垮整个分析）。"""
    global _KIN
    if _KIN is None:
        cands = []
        try:
            import rospkg
            cands.append(os.path.join(rospkg.RosPack().get_path("grasp_hexapod_control"), "scripts"))
        except Exception:
            pass
        cands.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "grasp_hexapod_control", "scripts"))
        _KIN = False
        for c in cands:
            if not os.path.isfile(os.path.join(c, "kinematics.py")):
                continue
            try:
                sys.path.insert(0, c)
                from kinematics import GraspKinematic
                _KIN = GraspKinematic()
                break
            except Exception as e:  # noqa: BLE001
                print(f"[推进比] 导入 kinematics 失败（{c}）：{e}", file=sys.stderr)
        if _KIN is False:
            print("[推进比] 找不到 grasp_hexapod_control/scripts/kinematics.py，推进比记 NaN", file=sys.stderr)
    return _KIN or None


# 与 grasp_hexapod_control/bench/servo_loop/analyze.py 保持一致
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


# 与 grasp_hexapod_control/bench/servo_loop/analyze.py 保持一致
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


PUSH_KEYS = ("push_fb_pct", "push_des_pct", "push_fb_yaw_pct", "push_des_yaw_pct", "push_fb_tmask_pct",
             "push_fb_tmask_yaw_pct", "tmask_lag_frames")
TMASK_MAX_LAG = 10


def kinematic_push(data, seg):
    """move 段 [t0+1.5, t1-0.2] 内机身实际位移/指令位移（%），返回 dict（键见 PUSH_KEYS）。

    base 系 x=右、y=前（bench 约定）。cmd_vel 到控制器：right=linear.y、forward=linear.x、yaw=angular.z
    （mode_walk.cpp cmdVelCallback）。反馈角用 pos 硬件时间戳，目标角用 des 录包时间，线性插值到 30 Hz 网格。
    - push_fb_pct / push_des_pct：有平移指令取平移比，纯偏航取偏航比；接触集合用各自足端的几何判定。
    - push_*_yaw_pct：偏航比（yaw 变化 / (wz·时长)），无偏航指令为 NaN；组合运动时与平移比并列。
    - push_fb_tmask_pct / push_fb_tmask_yaw_pct：机身运动用反馈足端，接触集合改用目标足端的几何判定（目标后移 L 帧对齐反馈，
      带载膝下垂会让支撑足比规划高几毫米，反馈自身的几何判定会误判离地）。
      L 按段在 0..10 帧里取全部关节 目标 vs 反馈 误差 RMS 最小者，写入 tmask_lag_frames。
    """
    nan = float("nan")
    out = {k: nan for k in PUSH_KEYS}
    t0, t1 = seg["t0"] + 1.5, seg["t1"] - 0.2
    if t1 - t0 < 1.0:
        return out
    kin = _get_kin()
    if kin is None:
        return out
    dtg = 1.0 / 30.0
    g = np.arange(t0, t1, dtg)
    if len(g) < 3:
        return out

    def interp(src, tg):
        Q = np.zeros((len(tg), 6, 3))
        for li, l in enumerate(LEGS):
            A = data[src][l]
            for j in range(3):
                Q[:, li, j] = np.interp(tg, A[:, 0], A[:, 2 + j])
        return Q

    for l in LEGS:
        if len(data["des"][l]) < 2 or len(data["pos"][l]) < 2:
            return out
    Qd, Qp = interp("des", g), interp("pos", g)
    right, fwd, yaw = seg.get("vy", 0.0), seg.get("vx", 0.0), seg.get("wz", 0.0)
    dur = g[-1] - g[0]
    has_tr = abs(right) + abs(fwd) > 1e-6
    has_yaw = abs(yaw) > 1e-6

    def feet(Q):
        return np.array([kin.forward_base(q) for q in Q])

    def ratios(F, m):
        """(主列, 偏航比)：有平移取平移比，纯偏航取偏航比；偏航比仅在 wz≠0 时给出。"""
        d = body_motion(F, m)
        yr = float(100 * d[2] / (yaw * dur)) if has_yaw else nan
        if not has_tr:
            return yr, yr
        v = np.array([right, fwd])
        return float(100 * (d[:2] @ v) / (v @ v) / dur), yr

    Fp, Fd = feet(Qp), feet(Qd)
    out["push_fb_pct"], out["push_fb_yaw_pct"] = ratios(Fp, contact_masks(Fp))
    out["push_des_pct"], out["push_des_yaw_pct"] = ratios(Fd, contact_masks(Fd))
    if not (has_tr or has_yaw):
        out["push_fb_pct"] = out["push_des_pct"] = nan
        return out

    # 目标 vs 反馈：目标后移 L 帧（用 g - L·dt 处的目标）使误差 RMS 最小
    best, lagf = np.inf, 0
    for L in range(TMASK_MAX_LAG + 1):
        Qd_l = interp("des", g - L * dtg)  # 反馈 Qp 不随 L 变，不重算
        rms = float(np.sqrt(np.mean((Qd_l - Qp) ** 2)))
        if rms < best:
            best, lagf = rms, L
    Fd_s = feet(interp("des", g - lagf * dtg))
    out["push_fb_tmask_pct"], out["push_fb_tmask_yaw_pct"] = ratios(Fp, contact_masks(Fd_s))
    out["tmask_lag_frames"] = int(lagf)
    return out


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


def clip_frame_frac(data, t0, t1):
    """该段内"至少一个关节顶到单帧限幅"的控制帧占比：每条腿用自己的目标帧，按最近时刻（≤15 ms）对齐到 lb 的帧。"""
    D0 = data["des"][LEGS[0]]
    if len(D0) == 0:
        return 0.0
    ref = D0[(D0[:, 0] >= t0) & (D0[:, 0] < t1), 0]
    if len(ref) == 0:
        return 0.0
    hit = np.zeros(len(ref), bool)
    for l in LEGS:
        D, P = data["des"][l], data["pos"][l]
        if len(D) == 0 or len(P) == 0:
            continue
        idx = np.clip(np.searchsorted(D[:, 0], ref), 0, len(D) - 1)
        idx0 = np.clip(idx - 1, 0, len(D) - 1)
        idx = np.where(np.abs(D[idx0, 0] - ref) < np.abs(D[idx, 0] - ref), idx0, idx)
        near = np.abs(D[idx, 0] - ref) < 0.015
        on = D[idx, 1] > 0.5
        for j in range(3):
            fb = held(P[:, 0], P[:, 2 + j], D[idx, 0])
            prev = D[np.clip(idx - 1, 0, len(D) - 1), 2 + j]
            hit |= near & on & clip_mask(D[idx, 2 + j], fb, prev)
    return float(hit.mean())


# --------------------------------------------------------------------------
# 判定
# --------------------------------------------------------------------------
def verdicts(r):
    out = []  # (类别, 级别, 文本)
    for side, s in r["servo"].items():
        if s["hz_median"] < SERVO_HZ_MIN:
            out.append(("通信/舵机", "问题", f"{side} 板舵机节点实际频率中位数 {s['hz_median']:.1f} Hz（最低 {s['hz_min']:.1f}），"
                         f"跑不满 30 Hz；最长一圈 {s['max_loop_ms']:.0f} ms，超时 {s['overruns']} 次。总线读写占满了周期。"))
        elif s["overruns"] > 0.05 * 30 * s["windows"]:
            out.append(("通信/舵机", "注意", f"{side} 板有 {s['overruns']} 次单圈超时（>33 ms），最长 {s['max_loop_ms']:.0f} ms。"))
        if s["failures"]:
            out.append(("通信/舵机", "问题", f"{side} 板读位置失败（重试后仍失败）的舵机 ID：{s['failures']}；失败时整条腿该帧没有反馈。"))
        elif sum(s["retries"].values()) > 0:
            out.append(("通信/舵机", "注意", f"{side} 板读位置需要重试的舵机 ID：{s['retries']}。"))
    if not r["servo"]:
        out.append(("通信/舵机", "注意", "包里没有 'Servo timing' 日志：舵机诊断没开或没录到 /rosout_agg。"))
    fb = {l: v for l, v in r["timing"]["feedback"].items() if v}
    bad = {l: v for l, v in fb.items() if v["gap_frac"] > GAP_FRAC_WARN}
    if bad:
        out.append(("通信/舵机", "问题", "反馈缺帧（间隔 >50 ms）占比偏高：" +
                    "，".join(f"{l} {v['gap_frac'] * 100:.1f}%（最长 {v['max_ms']:.0f} ms）" for l, v in bad.items())))
    cm = [v for v in r["timing"]["command"].values() if v]
    if cm:
        rate = min(v["rate_hz"] for v in cm)
        if rate < SERVO_HZ_MIN:
            out.append(("控制链", "问题", f"控制器目标发布只有 {rate:.1f} Hz：控制器要等两块板都来新反馈才算一帧，"
                        "某块板慢或缺帧都会拖慢整个控制环。"))
    lag = r["lag_median_ms"]
    if np.isfinite(lag):
        lvl = "问题" if lag > LAG_WARN_MS else "正常"
        out.append(("延迟", lvl, f"目标→反馈总延迟 L 中位数 {lag:.0f} ms（含等待舵机节点下一圈、33 ms 插补、舵机响应、读回；"
                    f"正常约 60–100 ms，>{LAG_WARN_MS:.0f} ms 报警）。"))
        if r.get("guard"):
            g = r["guard"]
            out.append(("算法/控制器", "正常",
                        f"行走跟踪守卫已开启：单帧限幅相对上一帧目标（{g['rate_limit']:.1f} rad/s），不受反馈延迟影响；"
                        f"目标最多领先反馈 {g['envelope']:.2f} rad（包络）。下面的“限幅帧%”统计的是这两种截断。"))
        else:
            out.append(("算法/控制器", "问题" if r["v_eff"] < SWING_PLAN else "正常",
                        f"按实测 L，控制器单帧限幅（相对反馈 4 rad/s）允许的关节速度上限 = 4/(1+L/dt) = {r['v_eff']:.2f} rad/s；"
                        f"摆动规划用 {SWING_PLAN:.1f} rad/s。" + ("规划速度超过上限：即使舵机够快，控制器也会截断，实际走得比指令慢（算法侧限速）。"
                                                                 if r["v_eff"] < SWING_PLAN else "")))
    move = [s for s in r["segments"] if s["kind"] == "move"]
    clip_segs = [s for s in move if s["clip_any_frac"] > CLIP_FRAC_WARN]
    if clip_segs:
        worst = max(clip_segs, key=lambda s: s["clip_any_frac"])
        out.append(("算法/控制器", "注意", f"{len(clip_segs)}/{len(move)} 个运动段有 >5% 的控制帧被单帧限幅截断；"
                    f"最多：{worst['name']} {worst['clip_any_frac'] * 100:.0f}%（{worst['worst_clip_joint']}）。"))
    err = [(k, v) for k, v in r["overall"].items() if np.nan_to_num(v["errlag_p95_deg"]) > ERR_WARN_DEG]
    if err:
        slow = [k for k, v in err if np.nan_to_num(v["vcmd_p95"]) > 0.5
                and np.nan_to_num(v["vfb_p95"]) < SPEED_RATIO_WARN * v["vcmd_p95"]]
        out.append(("舵机响应", "问题", f"扣掉延迟后误差 p95 仍 >{ERR_WARN_DEG:.0f}° 的关节："
                    + "，".join(f"{k} {v['errlag_p95_deg']:.1f}°" for k, v in err[:8])
                    + (f"；其中实测速度明显低于指令（速度/力矩跟不上）：{slow}" if slow else "；速度跟得上，误差来自下垂/死区/冲击")))
    lim = [s for s in move if s["limit_any"]]
    if lim:
        out.append(("算法/控制器", "注意", "目标碰到关节限位（被截断）的段：" + "，".join(s["name"] for s in lim[:6])))
    jumps = sum(s["jumps"] for s in r["segments"])
    if jumps:
        out.append(("算法/控制器", "注意", f"目标相邻两帧跳变 >{JUMP_RAD:.2f} rad 共 {jumps} 次（算法侧突变）。"))
    vmax = max([np.nan_to_num(v["vfb_max"]) for v in r["overall"].values()] or [0.0])
    if vmax > 0:
        out.append(("舵机响应", "正常", f"本次实测最快关节角速度 {vmax:.2f} rad/s（受上面的限速约束，不等于舵机极限）。"))
    yaw = [s for s in move if s["imu"] and np.isfinite(s["imu"]["yaw_ratio"]) and abs(s["vx"]) + abs(s["vy"]) < 1e-6]
    if yaw and r["meta"].get("mode") == "load":
        lo = [s for s in yaw if s["imu"]["yaw_ratio"] < YAW_RATIO_WARN]
        if lo:
            out.append(("步态/地面", "注意", "原地转实测偏航角速度只有指令的：" +
                        "，".join(f"{s['name']} {s['imu']['yaw_ratio'] * 100:.0f}%" for s in lo) + "（截断或打滑）。"))
    for e in [e for e in r["events"] if e["level"] in ("ERROR", "FATAL")][:5]:
        out.append(("日志", "问题", f"{e['node']}: {e['text']} ×{e['count']}"))
    if r["aborted"]:
        out.append(("测试", "注意", f"测试中途停止：{r['aborted'][0].get('reason', '')}"))
    return out


def compare(results):
    """空载 vs 负载：只用两边都完成的运动段，逐关节对比；静止段对比下垂。"""
    by_mode = {r["meta"].get("mode"): r for r in results}
    if "noload" not in by_mode or "load" not in by_mode:
        return None, []
    a, b = by_mode["noload"], by_mode["load"]
    ka = {(s["i"], s["name"]) for s in a["segments"] if s["kind"] == "move"}
    kb = {(s["i"], s["name"]) for s in b["segments"] if s["kind"] == "move"}
    common = ka & kb
    ra = [s for s in a["segments"] if (s["i"], s["name"]) in common]
    rb = [s for s in b["segments"] if (s["i"], s["name"]) in common]
    still_a = [s for s in a["segments"] if s["kind"] == "still"]
    still_b = [s for s in b["segments"] if s["kind"] == "still"]
    rows = []
    for k in a["overall"]:
        if k not in b["overall"]:
            continue
        x = pool_joint(k, ra, a["overall"][k]["lag_ms"] / 1e3)
        y = pool_joint(k, rb, b["overall"][k]["lag_ms"] / 1e3)
        d0 = np.nanmean([s["joints"][k]["err_mean_deg"] for s in still_a if k in s["joints"]] or [np.nan])
        d1 = np.nanmean([s["joints"][k]["err_mean_deg"] for s in still_b if k in s["joints"]] or [np.nan])
        rows.append(dict(joint=k, lag0=x["lag_ms"], lag1=y["lag_ms"], err0=x["errlag_p95_deg"], err1=y["errlag_p95_deg"],
                         clip0=x["move_clip_frac"], clip1=y["move_clip_frac"], vfb0=x["vfb_p95"], vfb1=y["vfb_p95"],
                         droop0=d0, droop1=d1))
    notes = [f"对比只用两边都完成的 {len(common)} 个运动段。"]
    if rows:
        d_err = np.nanmedian([r["err1"] - r["err0"] for r in rows])
        d_lag = np.nanmedian([r["lag1"] - r["lag0"] for r in rows])
        c0 = np.mean([r["clip0"] for r in rows]); c1 = np.mean([r["clip1"] for r in rows])
        notes.append(f"落地相对空载：扣延迟误差 p95 中位数 {d_err:+.1f}°，延迟中位数 {d_lag:+.0f} ms，"
                     f"单帧限幅占比 {c0 * 100:.1f}% → {c1 * 100:.1f}%。")
        if np.nanmedian([r["err0"] for r in rows]) > ERR_WARN_DEG:
            notes.append("空载时误差就已经偏大：这部分来自舵机本身/通信/控制器，不是负载。")
        if d_err > 2.0 or c1 > 2 * c0 + 0.02:
            notes.append("落地后明显变差：负载（力矩不足/下垂/接触冲击）也是原因。")
        dd = [(r["joint"], r["droop1"] - r["droop0"]) for r in rows if np.isfinite(r["droop1"] - r["droop0"])]
        big = [f"{k} {d:+.1f}°" for k, d in sorted(dd, key=lambda kv: -abs(kv[1])) if abs(d) > DROOP_WARN_DEG]
        if big:
            notes.append("站立静差（落地 − 空载，带符号 = 承重下垂）超过 2° 的关节：" + "，".join(big[:6]))
    return rows, notes


# --------------------------------------------------------------------------
# 报告
# --------------------------------------------------------------------------
def fmt(x, f="{:.1f}"):
    return "—" if x is None or (isinstance(x, float) and not np.isfinite(x)) else f.format(x)


def render_md(results, cmp_rows, cmp_notes, figs):
    L = ["# 实机运动诊断报告", ""]
    for r in results:
        meta = r["meta"]
        title = {"noload": "空载（架空）", "load": "负载（落地）"}.get(meta.get("mode"), os.path.basename(r["bag"]))
        L += [f"## {title}", "", f"- 包：`{r['bag']}`"]
        for k, lab in (("battery_v", "电池电压"), ("payload", "负载说明"), ("note", "备注"), ("git", "代码版本")):
            if meta.get(k):
                L.append(f"- {lab}：{meta[k]}")
        if np.isfinite(r["lag_median_ms"]):
            if r.get("guard"):
                L.append(f"- **总延迟 L = {r['lag_median_ms']:.0f} ms；行走跟踪守卫开启**（限幅不再受延迟影响）")
            else:
                L.append(f"- **总延迟 L = {r['lag_median_ms']:.0f} ms → 控制器允许的关节速度上限 {r['v_eff']:.2f} rad/s**（摆动规划 {SWING_PLAN:.1f} rad/s）")
        L += ["", "### 结论", ""]
        for cat, lvl, text in verdicts(r):
            icon = {"问题": "❌", "注意": "⚠️", "正常": "✅"}.get(lvl, "•")
            L.append(f"- {icon} **[{cat}]** {text}")
        L += ["", "### 时序", "", "| 腿 | 反馈 Hz | 反馈最长间隔 ms | 反馈缺帧 | 目标 Hz | 目标最长间隔 ms | 反馈传输延迟 p95 ms |",
              "|---|---|---|---|---|---|---|"]
        for l in LEGS:
            f, c = r["timing"]["feedback"].get(l), r["timing"]["command"].get(l)
            L.append(f"| {l} | {fmt(f and f['rate_hz'])} | {fmt(f and f['max_ms'], '{:.0f}')} | {f['gaps'] if f else '—'} | "
                     f"{fmt(c and c['rate_hz'])} | {fmt(c and c['max_ms'], '{:.0f}')} | {fmt(r['timing']['latency_p95_ms'].get(l))} |")
        if r["servo"]:
            L += ["", "| 舵机板 | 实际 Hz 中位 | 最低 | 最长一圈 ms | 超时次数 | 读重试 | 读失败 |", "|---|---|---|---|---|---|---|"]
            for side, s in r["servo"].items():
                L.append(f"| {side} | {s['hz_median']:.1f} | {s['hz_min']:.1f} | {s['max_loop_ms']:.0f} | {s['overruns']} | "
                         f"{s['retries'] or '无'} | {s['failures'] or '无'} |")
        if r["control_tick"]:
            L.append(f"\n控制器单帧计算：平均 {r['control_tick']['mean_ms']:.2f} ms，最长 {r['control_tick']['max_ms']:.2f} ms。")
        if r["voltage"]:
            vmin = min(r["voltage"].items(), key=lambda kv: kv[1]["min"])
            L.append(f"\n舵机电压最低：{vmin[0]} {vmin[1]['min']:.2f} V。")
        L += ["", "### 各段", "",
              "| # | 段 | 指令 (前, 右, 偏航) | 限幅帧% | 限幅最多关节 | 扣延迟误差 p95° | 误差最大关节 | 指令/实测关节速度 p95 rad/s | 实测最快 rad/s | 推进 实测% | 推进 目标% | 推进 目标接触% (L帧) | 偏航 实测% | 偏航 目标% | 偏航 目标接触% | IMU |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for s in r["segments"]:
            imu = s["imu"]
            imu_txt = "—"
            if imu:
                imu_txt = f"ωz {imu['gz_mean']:+.2f}" + (f"（{imu['yaw_ratio'] * 100:.0f}%）" if np.isfinite(imu["yaw_ratio"]) else "") \
                          + f" 晃 {imu['roll_p2p']:.1f}/{imu['pitch_p2p']:.1f}°"
            L.append(f"| {s['i']} | {s['name']} | {s['vx']:+.2f}, {s['vy']:+.2f}, {s['wz']:+.2f} | {s['clip_any_frac'] * 100:.0f} | "
                     f"{s['worst_clip_joint'] if s['worst_clip_frac'] > 0 else '—'} | {fmt(s['worst_errlag_p95_deg'])} | {s['worst_err_joint']} | "
                     f"{s['vcmd_p95_max']:.2f} / {s['vfb_p95_max']:.2f} | {s['vfb_max']:.2f} | "
                     f"{fmt(s['push_fb_pct'], '{:.0f}')} | {fmt(s['push_des_pct'], '{:.0f}')} | "
                     f"{fmt(s['push_fb_tmask_pct'], '{:.0f}')}"
                     f"{'' if not np.isfinite(s['push_fb_tmask_pct']) else ' (' + str(s['tmask_lag_frames']) + ')'} | "
                     f"{fmt(s['push_fb_yaw_pct'], '{:.0f}')} | {fmt(s['push_des_yaw_pct'], '{:.0f}')} | "
                     f"{fmt(s['push_fb_tmask_yaw_pct'], '{:.0f}')} | {imu_txt} |")
        L += ["", "### 各关节（整段行走）", "",
              "| 关节 | 延迟 ms | 相关 | 误差 RMS° | 扣延迟 RMS° | 扣延迟 p95° | 运动段限幅% | 限位% | 指令速度 p95/最大 | 实测速度 p95/最大 | 跳变 |",
              "|---|---|---|---|---|---|---|---|---|---|---|"]
        for k, v in r["overall"].items():
            L.append(f"| {k} | {fmt(v['lag_ms'], '{:.0f}')} | {fmt(v['corr'], '{:.2f}')} | {fmt(v['err_rms_deg'])} | {fmt(v['errlag_rms_deg'])} | "
                     f"{fmt(v['errlag_p95_deg'])} | {v['move_clip_frac'] * 100:.1f} | {v['limit_frac'] * 100:.1f} | "
                     f"{v['vcmd_p95']:.2f} / {v['vcmd_max']:.2f} | {fmt(v['vfb_p95'], '{:.2f}')} / {fmt(v['vfb_max'], '{:.2f}')} | {v['jumps']} |")
        if r["events"]:
            L += ["", "### 日志事件（WARN 以上与关键状态）", "", "| 级别 | 节点 | 内容 | 次数 |", "|---|---|---|---|"]
            for e in r["events"][:15]:
                L.append(f"| {e['level']} | {e['node']} | {e['text'].replace('|', '/')} | {e['count']} |")
        if r["modes"]:
            L += ["", "模式状态变化：" + " → ".join(f"{m['mode']}/{m['status']}" for m in r["modes"][:20])]
        for f in figs.get(r["bag"], []):
            L += ["", f"![{os.path.basename(f)}]({os.path.basename(f)})"]
        L.append("")
    if cmp_rows:
        L += ["## 空载 vs 负载", ""] + [f"- {n}" for n in cmp_notes] + ["",
              "| 关节 | 延迟 ms 空/地 | 扣延迟 p95° 空/地 | 限幅% 空/地 | 实测速度 p95 空/地 | 站立静差° 空/地 |", "|---|---|---|---|---|---|"]
        for c in cmp_rows:
            L.append(f"| {c['joint']} | {fmt(c['lag0'], '{:.0f}')} / {fmt(c['lag1'], '{:.0f}')} | {fmt(c['err0'])} / {fmt(c['err1'])} | "
                     f"{c['clip0'] * 100:.1f} / {c['clip1'] * 100:.1f} | {fmt(c['vfb0'], '{:.2f}')} / {fmt(c['vfb1'], '{:.2f}')} | "
                     f"{fmt(c['droop0'], '{:+.1f}')} / {fmt(c['droop1'], '{:+.1f}')} |")
        for f in figs.get("compare", []):
            L += ["", f"![{os.path.basename(f)}]({os.path.basename(f)})"]
    L += ["", "## 名词", "",
          "- **总延迟 L**：目标速度曲线与实测速度曲线错开多少时间最吻合（各关节中位数）。",
          "- **关节速度上限 4/(1+L/dt)**：walk 每帧目标相对最新反馈最多走 0.133 rad，反馈晚 L，步长就要多覆盖 v·L，所以 L 越大允许的速度越低。",
          "- **限幅帧%**：目标相对最新反馈的单帧步长被截到 0.133 rad 的帧占比。",
          "- **扣延迟误差**：把目标往后挪一个延迟再比较的误差。延迟大而它小 = 只是慢；它也大 = 跟不上或被负载拖住。",
          "- **指令/实测关节速度**：目标每帧变化 ×30，与反馈对时间求导。实测明显低于指令 = 舵机速度饱和。",
          "- **IMU ωz（%）**：原地转时机身实测偏航角速度及其与指令之比，只在落地时有意义。"]
    return "\n".join(L) + "\n"


def setup_mpl():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    # 报告图随包保存、常在普通看图软件里打开：固定白底，只补中文字体。
    plt.style.use("default")
    names = {f.name for f in font_manager.fontManager.ttflist}
    cjk = [n for n in ("Noto Sans CJK SC", "Source Han Sans SC", "Source Han Serif SC", "Noto Serif CJK SC",
                       "WenQuanYi Micro Hei", "WenQuanYi Zen Hei", "SimHei", "Droid Sans Fallback") if n in names]
    plt.rcParams["font.family"] = "sans-serif"
    plt.rcParams["font.sans-serif"] = cjk + ["DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    return plt


COLORS = ["#d97757", "#61aaf2", "#8db06a", "#e9b949", "#b1b9f9", "#ff6b80"]


def plot_bag(r, data, out):
    global GUARD
    GUARD = r.get("guard")
    plt = setup_mpl()
    name = {"noload": "noload", "load": "load"}.get(r["meta"].get("mode"), os.path.splitext(os.path.basename(r["bag"]))[0])
    t_ref = r["t_ref"]
    files = []
    move = [s for s in r["segments"]]

    def shade(ax):
        for s in move:
            if s["kind"] == "move":
                ax.axvspan(s["t0"] - t_ref, s["t1"] - t_ref, color="#a39e93", alpha=0.12, lw=0)

    # 1 时序
    fig, axs = plt.subplots(2, 1, figsize=(11, 5.5))
    for k, l in enumerate(LEGS):
        P = data["pos"][l]
        if len(P) > 2:
            axs[0].plot(P[1:, 0] - t_ref, np.diff(P[:, 0]) * 1e3, ".", ms=2, color=COLORS[k], label=f"{l} 反馈")
    axs[0].axhline(1e3 / 30, color="#a39e93", lw=0.8, ls="--")
    axs[0].set_ylabel("反馈间隔 ms"); axs[0].legend(ncol=6, fontsize=7, markerscale=4); shade(axs[0])
    axs[0].set_ylim(0, max(120, axs[0].get_ylim()[1] if axs[0].lines else 120))
    for k, (side, s) in enumerate(r["servo"].items()):
        axs[1].plot(np.array(s["series"]["t"]) - t_ref, s["series"]["hz"], "-o", ms=3, color=COLORS[k], label=f"{side} 实际 Hz")
    axs[1].axhline(30, color="#a39e93", lw=0.8, ls="--")
    axs[1].set_ylabel("舵机节点频率 Hz"); axs[1].set_xlabel("时间 s（灰色 = 运动段）"); shade(axs[1])
    if r["servo"]:
        axs[1].legend(fontsize=8)
    axs[0].set_title(f"{name} · 时序", loc="left")
    fig.tight_layout(); f = os.path.join(out, f"{name}_timing.png"); fig.savefig(f, dpi=110); plt.close(fig); files.append(f)

    # 2 各段 × 关节热图
    segs = [s for s in r["segments"] if s["kind"] in ("move", "still")]
    if segs:
        keys = [f"{l}_{j}" for l in LEGS for j in JOINTS]
        clip = np.array([[s["joints"].get(k, {}).get("clip_frac", np.nan) * 100 for k in keys] for s in segs])
        err = np.array([[s["joints"].get(k, {}).get("errlag_p95_deg", np.nan) for k in keys] for s in segs])
        fig, axs = plt.subplots(1, 2, figsize=(15, 0.32 * len(segs) + 2.2))
        for ax, M, title, vmax in ((axs[0], clip, "单帧限幅帧 %", max(10, np.nanmax(clip) if np.isfinite(clip).any() else 10)),
                                   (axs[1], err, "扣延迟误差 p95 °", max(5, np.nanmax(err) if np.isfinite(err).any() else 5))):
            im = ax.imshow(M, aspect="auto", cmap="Oranges", vmin=0, vmax=vmax)
            ax.set_xticks(range(len(keys))); ax.set_xticklabels(keys, rotation=70, fontsize=7)
            ax.set_yticks(range(len(segs))); ax.set_yticklabels([s["name"] for s in segs], fontsize=7)
            ax.set_title(title, loc="left"); fig.colorbar(im, ax=ax, fraction=0.03)
        fig.tight_layout(); f = os.path.join(out, f"{name}_segments.png"); fig.savefig(f, dpi=110); plt.close(fig); files.append(f)

    # 3 每条腿 目标 vs 反馈
    for l in LEGS:
        D, P = data["des"][l], data["pos"][l]
        if len(D) < 5 or len(P) < 5:
            continue
        fig, axs = plt.subplots(2, 1, figsize=(13, 5), sharex=True, gridspec_kw=dict(height_ratios=[2, 1]))
        for j, jn in enumerate(JOINTS):
            axs[0].plot(D[:, 0] - t_ref, np.degrees(D[:, 2 + j]), color=COLORS[j], lw=0.8, ls="--")
            axs[0].plot(P[:, 0] - t_ref, np.degrees(P[:, 2 + j]), color=COLORS[j], lw=1.1, label=jn)
            c = held(D[:, 0], D[:, 2 + j], P[:, 0])
            axs[1].plot(P[:, 0] - t_ref, np.degrees(P[:, 2 + j] - c), color=COLORS[j], lw=0.8)
            fb_at = held(P[:, 0], P[:, 2 + j], D[:, 0])
            hit = clip_mask(D[:, 2 + j], fb_at, np.r_[np.nan, D[:-1, 2 + j]])
            if hit.any():
                axs[0].plot(D[hit, 0] - t_ref, np.degrees(D[hit, 2 + j]), "x", ms=4, color=COLORS[j])
        for ax in axs:
            shade(ax)
        axs[0].set_ylabel("角度 °（虚线目标，× 限幅）"); axs[1].set_ylabel("反馈−目标 °"); axs[1].set_xlabel("时间 s")
        axs[0].legend(ncol=3, fontsize=8); axs[0].set_title(f"{name} · {l}", loc="left")
        fig.tight_layout(); f = os.path.join(out, f"{name}_{l}.png"); fig.savefig(f, dpi=100); plt.close(fig); files.append(f)
    return files


def plot_compare(cmp_rows, out):
    plt = setup_mpl()
    keys = [c["joint"] for c in cmp_rows]
    x = np.arange(len(keys))
    fig, axs = plt.subplots(3, 1, figsize=(13, 7.5), sharex=True)
    for ax, k0, k1, lab, sc in ((axs[0], "lag0", "lag1", "延迟 ms", 1), (axs[1], "err0", "err1", "扣延迟误差 p95 °", 1),
                                (axs[2], "clip0", "clip1", "运动段限幅 %", 100)):
        ax.bar(x - 0.2, [np.nan_to_num(c[k0]) * sc for c in cmp_rows], 0.4, color="#61aaf2", label="空载")
        ax.bar(x + 0.2, [np.nan_to_num(c[k1]) * sc for c in cmp_rows], 0.4, color="#d97757", label="落地")
        ax.set_ylabel(lab)
    axs[0].legend(fontsize=8)
    axs[2].set_xticks(x); axs[2].set_xticklabels(keys, rotation=70, fontsize=8)
    fig.tight_layout(); f = os.path.join(out, "compare.png"); fig.savefig(f, dpi=110); plt.close(fig)
    return [f]


def resolve_bags(inputs):
    bags = []
    for p in inputs:
        p = os.path.expanduser(p)
        if os.path.isdir(p):
            for n in ("noload.bag", "load.bag"):
                if os.path.exists(os.path.join(p, n)):
                    bags.append(os.path.join(p, n))
        elif p.endswith(".bag") and os.path.exists(p):
            bags.append(p)
        else:
            print(f"跳过：{p}（不是会话目录也不是 .bag）")
    return bags


def run(inputs, out=None, plots=True, quiet=False):
    bags = resolve_bags(inputs)
    if not bags:
        print("没有找到可分析的 .bag。")
        return None
    out = out or os.path.join(os.path.dirname(os.path.abspath(bags[0])), "report")
    os.makedirs(out, exist_ok=True)
    results, figs = [], {}
    for b in bags:
        if not quiet:
            print(f"分析 {b} …", flush=True)
        r, data = analyze_bag(b)
        results.append(r)
        if plots:
            try:
                figs[b] = plot_bag(r, data, out)
            except Exception as e:  # noqa: BLE001  画图失败不影响报告
                print(f"  画图失败（不影响报告）：{e}")
    cmp_rows, cmp_notes = compare(results)
    if cmp_rows and plots:
        try:
            figs["compare"] = plot_compare(cmp_rows, out)
        except Exception as e:  # noqa: BLE001
            print(f"  对比图失败：{e}")
    md = render_md(results, cmp_rows, cmp_notes, figs)
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write(md)
    for r in results:
        for s in r["segments"]:
            s.pop("joints", None)
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump(scrub_nan(dict(results=results, compare=cmp_rows, compare_notes=cmp_notes)), f, ensure_ascii=False, indent=1,
                  allow_nan=False, default=str)
    return dict(out=out, results=results, compare_notes=cmp_notes, md=md)


def print_brief(res):
    """终端里只打印结论，细节看 summary.md。"""
    for r in res["results"]:
        title = {"noload": "空载（架空）", "load": "负载（落地）"}.get(r["meta"].get("mode"), os.path.basename(r["bag"]))
        print(f"\n── {title} ──")
        for cat, lvl, text in verdicts(r):
            icon = {"问题": "✗", "注意": "!", "正常": "✓"}.get(lvl, "•")
            print(f"  {icon} [{cat}] {text}")
    for n in res["compare_notes"]:
        print(f"  ⇄ {n}")
    print(f"\n完整报告：{os.path.join(res['out'], 'summary.md')}（图在同一目录）")


def main():
    ap = argparse.ArgumentParser(description="分析 motion_diag.py 录下的 rosbag")
    ap.add_argument("inputs", nargs="+", help="会话目录或 .bag 文件")
    ap.add_argument("--out", default=None, help="报告目录（默认 会话目录/report）")
    ap.add_argument("--no-plots", action="store_true", help="不画图（机器人上没有 matplotlib 时用）")
    a = ap.parse_args()
    res = run(a.inputs, a.out, plots=not a.no_plots)
    if res is None:
        sys.exit(1)
    print_brief(res)


if __name__ == "__main__":
    main()
