"""Print a motion plan, or explicitly run it against private mock boards."""
import argparse
import json
import math
from pathlib import Path
import sys


def build_plan(level, vmax, move_s, rest_s):
    if not 0 < vmax <= 0.20 or not all(math.isfinite(t) and t > 0 for t in (move_s, rest_s)):
        raise ValueError("max speed must be in (0, 0.20] and durations finite and positive")
    if level == "smoke":
        v = min(vmax, 0.04)
        return [dict(group="直行", name="前进", kind="move", vx=v, vy=0., wz=0., dur=1.5, i=0),
                dict(group="直行", name="停", kind="rest", vx=0., vy=0., wz=0., dur=1., i=1)]
    if level not in ("quick", "full"):
        raise ValueError("unknown level")
    steps = []
    fractions = [0.25, 0.5, 0.75, 1.] if level == "full" else [0.5, 1.]
    yaw_max = vmax / 0.2095

    def add(group, name, kind, duration, x=0., y=0., yaw=0.):
        steps.append(dict(i=len(steps), group=group, name=name, kind=kind, dur=duration,
                          vx=round(x, 3), vy=round(y, 3), wz=round(yaw, 3)))
        if kind == "move":
            add(group, "停", "rest", rest_s)

    add("静止", "静止站立", "still", 4.)
    for group, pairs in (("直行", (("前进", 1, 0), ("后退", -1, 0))),
                         ("横移", (("右移", 0, 1), ("左移", 0, -1))),
                         ("斜行", (("右前", 1, 1), ("左后", -1, -1), ("左前", 1, -1), ("右后", -1, 1)))):
        for fraction in (fractions[1::2] if group == "斜行" else fractions):
            speed = fraction * vmax
            axis = speed / math.sqrt(2.) if group == "斜行" else speed
            for label, x, y in pairs:
                add(group, f"{label} {speed:.2f}", "move", move_s, axis * x, axis * y)
    for fraction in fractions:
        yaw = fraction * yaw_max
        for sign, direction in (("+", 1), ("-", -1)):
            add("原地转", f"偏航{sign} {yaw:.2f}", "move", move_s, yaw=direction * yaw)
    for label, direction in (("前进+偏航+", 1), ("后退+偏航-", -1)):
        add("组合", f"{label} {vmax/2:.2f}/{yaw_max/2:.2f}", "move", move_s,
            x=direction * vmax/2, yaw=direction * yaw_max/2)
    add("静止", "结束静止", "still", 4.)
    return steps


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--level", choices=["quick", "full", "smoke"])
    parser.add_argument("--max-speed", "--vmax", type=float, default=0.20)
    parser.add_argument("--move-time", type=float, default=5.0)
    parser.add_argument("--rest-time", type=float, default=2.0)
    parser.add_argument("--record-new", type=Path, metavar="NEW_BAG")
    args = parser.parse_args()
    try:
        levels = [args.level] if args.level else ["quick", "full"]
        plans = {level: build_plan(level, args.max_speed, args.move_time, args.rest_time) for level in levels}
        if args.record_new is not None:
            level = args.level or "quick"
            plan = plans[level]
            if sum(step["dur"] for step in plan) > 3500:
                raise ValueError("recorded plan exceeds the analyzer time budget")
            from .record import record
            result = record(args.record_new.expanduser(), plan)
            result["level"] = level
        else:
            result = plans
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    except (OSError, RuntimeError, ValueError, KeyboardInterrupt) as error:
        print(f"motion_diag: {error}", file=sys.stderr)
        return 1
    return 0
