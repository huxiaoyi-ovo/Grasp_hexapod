#!/usr/bin/env python3
"""实机运动诊断：自动起控制链，自动下发多方向速度指令，空载/负载各录一个 rosbag，结束自动出报告。

一条命令开箱即用（工作空间根目录）：
    ./motion_diag.sh                     # 全程交互引导：空载 → 负载
    ./motion_diag.sh --mode load --level quick
    ./motion_diag.sh --dry-run           # 只看测试计划，不连 ROS、不动机器人
程序自己做：加载环境、单线程 BLAS、roslaunch 控制链（不起遥控节点，只留手柄监视急停）、
自检、录包、回站姿、进入 walk、按计划发 /cmd_vel、停步、存包、关控制链、分析。
人只做：把机器人架空 / 放到地上，按提示回车。
急停：回车 / Ctrl-C / 手柄任意键 → 立即冻结在当前姿态；确认安全后回车，腿落地并结束。
结果：~/motion_diag/<时间>/{noload,load}.bag、*_meta.json、launch.log、report/summary.md 和图。
离线重新分析：./motion_diag.sh --analyze <结果目录>
"""
import argparse
import datetime
import json
import math
import os
import select
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time

LEGS = ["lb", "lf", "lm", "rb", "rf", "rm"]
FEEDBACK_TOPICS = [f"/{l}_pos" for l in LEGS]
COMMAND_TOPICS = [f"/{l}_des" for l in LEGS]
CMD_VEL = "/cmd_vel"
HOLD_TOPIC = "/grasp_hexapod/hold_motion"
SWITCH_SRV = "/grasp_hexapod/switch_mode"
MODE_STATUS = "/grasp_hexapod/mode_status"
MARKER = "/motion_diag/segment"
IMU_TOPICS = ["/grasp_hexapod/imu", "/imu"]
RECORD_TOPICS = (FEEDBACK_TOPICS + COMMAND_TOPICS +
                 [CMD_VEL, MARKER, MODE_STATUS, HOLD_TOPIC, "/rosout_agg", "/joy"] + IMU_TOPICS)
BT_NODE = "/grasp_hexapod_bt_control"
SERVO_NODES = ["/servo_left_node", "/servo_right_node"]
FOOT_RADIUS = 0.2095          # 站姿足端到机身中心平均半径（control 的 foot_init_base）
GAIT_FOOT_SPEED = 0.20        # approach_mode max_foot_planar_speed：平移 + r·|偏航| 的预算
CMD_RATE = 30.0
FEEDBACK_STALE_S = 0.5
DEFAULT_OUT = os.path.expanduser("~/motion_diag")

MODE_TEXT = {
    "noload": dict(
        title="空载测试（架空）",
        why="六条腿悬空，舵机只带腿自重：看舵机本身的速度、延迟和通信。",
        setup=["用支架或箱子托住机身底部，六只脚离开台面 ≥ 6 cm；支架不要伸到腿下面。",
               "转一圈确认：每条腿向前、向后、向外摆动的范围里没有支架、线缆和手。",
               "电池充满，电源开关在手边。"]),
    "load": dict(
        title="负载测试（落地）",
        why="机器人站在地上自己走，舵机承受机身重量：和空载对比，看哪些问题是负载带来的。",
        setup=["放在平整、不太滑的地面上，按下面提示留出空地（每组往返，大致回到原位）。",
               "线缆留足长度，不要被腿勾住；一人在旁边随时准备扶。"]),
}


def say(text=""):
    print(text, flush=True)


def hr(title=""):
    say("\n" + "─" * 8 + (f" {title} " if title else "") + "─" * max(4, 56 - 2 * len(title)))


def ask(prompt, default=None, choices=None):
    """读一行输入；choices 给出时只接受这些（小写）。"""
    while True:
        suffix = f" [{default}]" if default not in (None, "") else ""
        try:
            text = input(f"{prompt}{suffix}：").strip()
        except EOFError:
            text = ""
        if not text and default is not None:
            text = str(default)
        if choices is None or text.lower() in choices:
            return text.lower() if choices else text
        say(f"  请输入 {' / '.join(c or '回车' for c in choices)} 之一。")


# --------------------------------------------------------------------------
# 测试计划
# --------------------------------------------------------------------------
def build_plan(level, vmax, move_s, rest_s):
    """返回段列表。指令约定与控制器一致：linear.x=前，linear.y=右，angular.z=偏航。"""
    yaw_max = vmax / FOOT_RADIUS
    fr = [0.25, 0.5, 0.75, 1.0] if level == "full" else [0.5, 1.0]
    diag = [0.5, 1.0] if level == "full" else [1.0]
    plan = [dict(group="静止", name="静止站立", kind="still", vx=0.0, vy=0.0, wz=0.0, dur=4.0)]

    def mv(group, name, vx=0.0, vy=0.0, wz=0.0):
        plan.append(dict(group=group, name=name, kind="move", vx=round(vx, 3), vy=round(vy, 3), wz=round(wz, 3), dur=move_s))
        plan.append(dict(group=group, name="停", kind="rest", vx=0.0, vy=0.0, wz=0.0, dur=rest_s))

    for f in fr:
        s = f * vmax
        mv("直行", f"前进 {s:.2f}", vx=s)
        mv("直行", f"后退 {s:.2f}", vx=-s)
    for f in fr:
        s = f * vmax
        mv("横移", f"右移 {s:.2f}", vy=s)
        mv("横移", f"左移 {s:.2f}", vy=-s)
    for f in diag:
        c = f * vmax / math.sqrt(2.0)
        mv("斜行", f"右前 {f * vmax:.2f}", vx=c, vy=c)
        mv("斜行", f"左后 {f * vmax:.2f}", vx=-c, vy=-c)
        mv("斜行", f"左前 {f * vmax:.2f}", vx=c, vy=-c)
        mv("斜行", f"右后 {f * vmax:.2f}", vx=-c, vy=c)
    for f in fr:
        w = f * yaw_max
        mv("原地转", f"偏航+ {w:.2f}", wz=w)
        mv("原地转", f"偏航- {w:.2f}", wz=-w)
    mv("组合", f"前进+偏航+ {0.5 * vmax:.2f}/{0.5 * yaw_max:.2f}", vx=0.5 * vmax, wz=0.5 * yaw_max)
    mv("组合", f"后退+偏航- {0.5 * vmax:.2f}/{0.5 * yaw_max:.2f}", vx=-0.5 * vmax, wz=-0.5 * yaw_max)
    plan.append(dict(group="静止", name="结束静止", kind="still", vx=0.0, vy=0.0, wz=0.0, dur=4.0))
    for i, s in enumerate(plan):
        s["i"] = i
    return plan


def plan_summary(plan):
    moves = [s for s in plan if s["kind"] == "move"]
    groups = []
    for s in plan:
        if s["group"] not in groups:
            groups.append(s["group"])
    return dict(total_s=sum(s["dur"] for s in plan), n_moves=len(moves), groups=groups,
                reach_x=max((abs(s["vx"]) * s["dur"] for s in moves), default=0.0),
                reach_y=max((abs(s["vy"]) * s["dur"] for s in moves), default=0.0))


def print_plan(plan):
    info = plan_summary(plan)
    say(f"  共 {info['n_moves']} 个运动段，约 {info['total_s'] / 60:.1f} 分钟。"
        "指令约定：前进 = linear.x>0，右移 = linear.y>0，偏航+ = angular.z>0。")
    for g in info["groups"]:
        items = [s["name"] for s in plan if s["group"] == g and s["kind"] != "rest"]
        say(f"    · {g}：{'，'.join(items)}")
    return info


# --------------------------------------------------------------------------
# 控制链（自动 roslaunch）
# --------------------------------------------------------------------------
def launch_cmd(voltage_read, extra):
    return (["roslaunch", "grasp_hexapod_bt_control", "control_only.launch",
             "start_remote:=false",            # 不起遥控节点：它空闲也发零速度，X/Y/LB/START 会触发攀爬/对接
             "start_dock_perception:=false",   # 不需要相机识别，省 CPU
             "servo_diagnostics:=true",
             f"voltage_read:={'true' if voltage_read else 'false'}"] + list(extra))


def running_stack():
    """本机已在运行的控制链/舵机进程 [(pid, 命令行)]（不含本程序）。"""
    found = []
    me = os.getpid()
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == me:
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode(errors="ignore").strip()
        except OSError:
            continue
        if not cmd or "motion_diag" in cmd:
            continue
        if any(k in cmd for k in ("servo_node", "bt_control_node", "remote_control_node",
                                  "real_control_node", "run_real")) or ("roslaunch" in cmd and "grasp_hexapod" in cmd):
            found.append((int(pid), cmd))
    return found


def stop_pids(pids):
    """SIGINT → SIGTERM → SIGKILL。舵机节点退出不卸力，机器人保持当前姿态。"""
    for sig, wait in ((signal.SIGINT, 15.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        for p in pids:
            try:
                os.kill(p, sig)
            except (ProcessLookupError, PermissionError):
                pass
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait:
            if not running_stack():
                return True
            time.sleep(0.3)
        pids = [p for p, _ in running_stack()]
    return not running_stack()


def wait_ready(proc=None, timeout=None):
    """等 master、控制节点+切换服务、两块舵机板、六条腿反馈全部就绪。
    proc 为空 = 人工在别的终端启动：不限时，输入 q 回车退出。"""
    import rosgraph
    steps = ["ROS master", "控制节点", "舵机节点", "六腿反馈"]
    t0 = time.monotonic()
    done = 0
    while timeout is None or time.monotonic() - t0 < timeout:
        if proc is not None and proc.poll() is not None:
            say("")
            return False, "launch 进程退出了"
        if proc is None and sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
            if sys.stdin.readline().strip().lower() == "q":
                return False, "操作员退出"
        try:
            if rosgraph.is_master_online():
                done = max(done, 1)
                pubs, _, srvs = rosgraph.Master("/motion_diag_probe").getSystemState()
                pubs, srvs = dict(pubs), dict(srvs)
                nodes = set(n for v in pubs.values() for n in v)
                if BT_NODE in nodes and SWITCH_SRV in srvs:
                    done = max(done, 2)
                if done >= 2 and all(n in nodes for n in SERVO_NODES):
                    done = max(done, 3)
                if done >= 3 and all(pubs.get(t) for t in FEEDBACK_TOPICS):
                    done = 4
        except Exception:  # noqa: BLE001  master 刚起来时可能短暂连不上
            pass
        sys.stdout.write("\r  等待就绪 {:5.1f}s   ".format(time.monotonic() - t0) +
                         "   ".join(("✓ " if k < done else "… ") + s for k, s in enumerate(steps)) + "    ")
        sys.stdout.flush()
        if done == 4:
            say("")
            time.sleep(2.0)
            return True, ""
        time.sleep(0.3)
    say("")
    return False, f"{timeout:.0f} 秒内没就绪（卡在：{steps[min(done, 3)]}）"


class Stack:
    """程序自己 roslaunch 的控制链，结束时自己关。"""

    def __init__(self, session, voltage_read, extra):
        self.cmd = launch_cmd(voltage_read, extra)
        self.proc = None
        self.log_path = os.path.join(session, "launch.log")

    def start(self):
        env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")  # 同 launch_real_cpp.sh：否则 30 Hz 掉到 ~17 Hz
        say("  启动：" + " ".join(self.cmd))
        say(f"  launch 日志：{self.log_path}")
        self.log = open(self.log_path, "w")
        self.proc = subprocess.Popen(self.cmd, stdout=self.log, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def explain_failure(self, why=""):
        try:
            with open(self.log_path, errors="ignore") as f:
                tail = f.read()[-4000:]
        except OSError:
            tail = ""
        low = tail.lower()
        hints = []
        if "/dev/tty" in low or "serial" in low:
            hints.append("串口打不开：检查舵机板线（左板 /dev/ttyTHS0，右板 /dev/ttyACM0）、是否被别的程序占用、"
                         "当前用户是否在 dialout 组（sudo usermod -aG dialout $USER 后重新登录）。")
        if "cannot locate" in low or "resource not found" in low or "is neither a launch file" in low:
            hints.append("找不到包或 launch：工作空间没编译（./build_release.sh）或没 source，请用 ./motion_diag.sh 启动。")
        if "address already in use" in low:
            hints.append("ROS master 端口被占：已有 roscore 在跑但连不上，先关掉它。")
        if "has died" in low:
            hints.append("有节点退出了：看上面日志里该节点的报错。")
        if "舵机节点" in why or "六腿反馈" in why or "missing" in low:
            hints.append("舵机没有反馈：确认舵机电源已打开、两块舵机板的线插好（左板 /dev/ttyTHS0，右板 /dev/ttyACM0），"
                         f"完整日志 {self.log_path} 里搜 servo 看串口报错。")
        say("  launch 日志最后几行：")
        for line in tail.strip().splitlines()[-12:]:
            say("    " + line[:160])
        for h in hints or ["按日志报错处理；处理不了就把整个结果目录发回来。"]:
            say("  → " + h)

    def stop(self):
        if self.proc is None:
            return
        if self.proc.poll() is not None:
            self.proc = None
            self.log.close()
            return
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=20)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.proc = None
        self.log.close()


def bring_up(args, session):
    """自检并保证控制链在跑。返回 Stack（程序自己起的）或 None（沿用别人起的）。"""
    hr("自检 & 启动控制链")
    found = running_stack()
    if found:
        say("  检测到已经在运行的控制链/舵机进程：")
        for p, c in found[:8]:
            say(f"    pid {p}: {c[:110]}")
        say("  测试需要固定配置（不起遥控节点、开舵机诊断），推荐由我关掉它们再按测试配置重启。")
        say("  关掉时舵机不卸力，机器人保持当前姿态；重启时舵机会先卸力（腿会软下来），所以请先架空或放平。")
        a = ask("  r = 关掉并重启（推荐）  u = 直接用现在这套  q = 退出", "r", choices=["r", "u", "q"])
        if a == "q":
            sys.exit(0)
        if a == "u":
            return None
        if not stop_pids([p for p, c in found if "roslaunch" in c] or [p for p, _ in found]):
            say("  ✗ 有进程关不掉，请在它的终端里 Ctrl-C，然后重新运行本程序。")
            sys.exit(2)
        say("  ✓ 已关闭")
    stack = Stack(session, args.voltage_read, args.launch_arg)
    stack.start()
    ok, why = wait_ready(stack.proc, timeout=60.0)
    if ok:
        say("  ✓ 控制链就绪")
        return stack
    say(f"  ✗ 自动启动失败：{why}")
    stack.explain_failure(why)
    stack.stop()
    say("\n  也可以你自己在另一个终端启动，我在这里等它就绪后继续：")
    say("    cd " + workspace_dir() + " && source devel/setup.bash && \\")
    say("    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 " + " ".join(launch_cmd(args.voltage_read, args.launch_arg)))
    say("  （启动后这里会自动继续；输入 q 回车退出）")
    ok, why = wait_ready(None, timeout=None)
    if not ok:
        sys.exit(2)
    say("  ✓ 控制链就绪")
    return None


def workspace_dir():
    here = os.path.dirname(os.path.realpath(__file__))
    ws = os.path.abspath(os.path.join(here, "..", "..", ".."))
    return ws if os.path.exists(os.path.join(ws, "devel", "setup.bash")) else os.path.expanduser("~/Grasp_hexapod")


# --------------------------------------------------------------------------
# 测试执行
# --------------------------------------------------------------------------
class MotionDiag:
    def __init__(self, args):
        import rospy
        from geometry_msgs.msg import Twist
        from grasp_hexapod_msgs.msg import ModeStatus
        from grasp_hexapod_msgs.srv import SwitchMode
        from sensor_msgs.msg import JointState, Joy
        from std_msgs.msg import String
        self.rospy, self.Twist, self.String, self.SwitchMode = rospy, Twist, String, SwitchMode
        self.args = args
        self.lock = threading.Lock()
        self.fb_last = {l: 0.0 for l in LEGS}
        self.fb_count = {l: 0 for l in LEGS}
        self.mode_status = None
        self.joy = None
        self.joy_base = None
        self.cmd = (0.0, 0.0, 0.0)
        self.streaming = False
        self.holding = False
        self.walk_thread = None
        self.walk_result = None
        self.rec = None
        self.completed = False
        self.tty = sys.stdin.isatty()

        rospy.init_node("motion_diag", anonymous=False, disable_signals=True)
        for l in LEGS:
            rospy.Subscriber(f"/{l}_pos", JointState, self._fb_cb, callback_args=l, queue_size=5, tcp_nodelay=True)
        rospy.Subscriber(MODE_STATUS, ModeStatus, self._mode_cb, queue_size=5)
        rospy.Subscriber("/joy", Joy, self._joy_cb, queue_size=5)
        self.cmd_pub = rospy.Publisher(CMD_VEL, Twist, queue_size=1, tcp_nodelay=True)
        self.hold_pub = rospy.Publisher(HOLD_TOPIC, String, queue_size=1, tcp_nodelay=True)
        self.marker_pub = rospy.Publisher(MARKER, String, queue_size=10, latch=True)
        self.timer = rospy.Timer(rospy.Duration(1.0 / CMD_RATE), self._tick)

    # ---- 回调 ----
    def _fb_cb(self, msg, leg):
        with self.lock:
            self.fb_last[leg] = time.monotonic()
            self.fb_count[leg] += 1

    def _mode_cb(self, msg):
        self.mode_status = (msg.mode, msg.status, msg.message)

    def _joy_cb(self, msg):
        self.joy = (list(msg.axes), list(msg.buttons))
        if self.joy_base is None:
            self.joy_base = self.joy

    def _tick(self, _event):
        # 30 Hz：持续发速度（walk 要求 0.2 s 内有新指令）；冻结时同时续 hold 租约（0.15 s）。
        if self.streaming:
            vx, vy, wz = self.cmd
            t = self.Twist()
            t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
            self.cmd_pub.publish(t)
        if self.holding:
            self.hold_pub.publish(self.String(data="motion_diag freeze"))

    def marker(self, **kw):
        kw["wall"] = time.time()
        self.marker_pub.publish(self.String(data=json.dumps(kw, ensure_ascii=False)))

    # ---- 预检 ----
    def preflight(self):
        import rosgraph
        rospy = self.rospy
        problems, notes, info = [], [], {}
        pubs, _, _ = rosgraph.Master(rospy.get_name()).getSystemState()
        pubs = dict(pubs)
        say("  … 统计 2 秒舵机反馈频率")
        with self.lock:
            c0 = dict(self.fb_count)
        time.sleep(2.0)
        with self.lock:
            rates = {l: (self.fb_count[l] - c0[l]) / 2.0 for l in LEGS}
        info["feedback_hz_preflight"] = rates
        say("    " + "  ".join(f"{l} {rates[l]:.0f}Hz" for l in LEGS))
        if any(rates[l] < 1 for l in LEGS):
            problems.append(f"这些腿没有反馈：{[l for l in LEGS if rates[l] < 1]}。检查舵机板供电和线。")
        elif any(rates[l] < 20 for l in LEGS):
            notes.append(f"有腿反馈偏慢（<20 Hz）：{[l for l in LEGS if rates[l] < 20]}。照常测，报告里会分析。")
        others = [n for n in pubs.get(CMD_VEL, []) if n != rospy.get_name()]
        if others:
            problems.append(f"{CMD_VEL} 上还有别的发布者 {others}，会和测试指令互相覆盖。选 r 让我按测试配置重启控制链。")
        info["params"] = {}
        for ns in [BT_NODE] + SERVO_NODES:
            try:
                info["params"][ns] = rospy.get_param(ns)
            except KeyError:
                pass
        bt_speed = info["params"].get(BT_NODE, {}).get("max_linear_speed")
        if bt_speed is not None and bt_speed < self.args.max_speed:
            notes.append(f"控制节点 max_linear_speed={bt_speed} 小于测试速度 {self.args.max_speed}，按 {bt_speed} 测。")
            self.args.max_speed = float(bt_speed)
        info["imu_topics"] = [t for t in IMU_TOPICS if pubs.get(t)]
        if not info["imu_topics"]:
            notes.append("没有 IMU 话题：报告里没有机身实际转速和晃动，其余照常。")
        if pubs.get("/joy"):
            say("  ✓ 手柄在线：测试中碰手柄任意键 = 急停冻结")
        else:
            notes.append("手柄不在线：急停只能用回车 / Ctrl-C，电源开关放在手边。")
        if not self.tty:
            notes.append("当前不是交互终端：回车急停不可用。")
        if shutil.disk_usage(self.args.out).free < 0.5e9:
            problems.append(f"{self.args.out} 磁盘剩余不足 0.5 GB。")
        for n in notes:
            say(f"  ! {n}")
        for p in problems:
            say(f"  ✗ {p}")
        info["notes"] = notes
        return problems, info

    # ---- 录包 ----
    def start_bag(self, path):
        import rosgraph
        name = "motion_diag_rec"
        self.rec_log = open(path + ".log", "w")
        self.rec = subprocess.Popen(["rosbag", "record", "-O", path, "--tcpnodelay"] + RECORD_TOPICS + [f"__name:={name}"],
                                    stdout=self.rec_log, stderr=subprocess.STDOUT, start_new_session=True)
        master = rosgraph.Master(self.rospy.get_name())
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            subs = dict(master.getSystemState()[1])
            if all(f"/{name}" in subs.get(t, []) for t in (FEEDBACK_TOPICS + COMMAND_TOPICS[:1] + ["/rosout_agg", MARKER])):
                time.sleep(0.5)
                return True
            if self.rec.poll() is not None:
                break
            time.sleep(0.2)
        return False

    def stop_bag(self, path):
        if self.rec is None:
            return
        try:
            os.killpg(self.rec.pid, signal.SIGINT)
            self.rec.wait(timeout=20)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            self.rec.kill()
        self.rec = None
        self.rec_log.close()
        active = path + ".active"
        if not os.path.exists(path) and os.path.exists(active):
            say("  … 包没正常收尾，正在修复（rosbag reindex）")
            if subprocess.call(["rosbag", "reindex", active], stdout=subprocess.DEVNULL) == 0:
                os.rename(active, path)
            else:
                say(f"  ✗ 修复失败，原始文件保留：{active}")

    # ---- 模式 ----
    def call_mode(self, mode):
        try:
            r = self.rospy.ServiceProxy(SWITCH_SRV, self.SwitchMode)(mode)
            return r.success, r.message
        except Exception as e:  # noqa: BLE001
            return False, f"服务调用失败：{e}"

    def go_home(self):
        """回站姿（阻塞服务放在线程里，期间可以中止）。"""
        box = {}
        th = threading.Thread(target=lambda: box.update(r=self.call_mode("home")), daemon=True)
        th.start()
        t0 = time.monotonic()
        while th.is_alive() and time.monotonic() - t0 < 30.0:
            reason = self.user_abort()
            if reason:
                self.holding = True          # hold 租约冻结 home 的回正轨迹
                return False, reason
            sys.stdout.write(f"\r    回站姿中 {time.monotonic() - t0:4.1f}s ")
            sys.stdout.flush()
            time.sleep(0.1)
        say("")
        if th.is_alive():
            return False, "30 秒内没回到站姿"
        ok, msg = box["r"]
        if not ok and "gripper" in msg:
            # home 等回正完成才返回，夹爪结果只是附带：站姿已到位。
            say(f"    ! 夹爪没响应（{msg}），不影响行走测试")
            return True, ""
        return ok, msg

    def start_walk(self):
        self.cmd = (0.0, 0.0, 0.0)
        self.streaming = True
        time.sleep(0.4)          # walk 第一帧就检查 /cmd_vel 新鲜度
        self.walk_result = None

        def run():
            self.walk_result = self.call_mode("walk")
        self.walk_thread = threading.Thread(target=run, daemon=True)
        self.walk_thread.start()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            if self.walk_result is not None:
                return False, self.walk_result[1]
            ms = self.mode_status
            if ms and ms[0] == "walk" and ms[1] == "running":
                return True, ""
            time.sleep(0.05)
        return False, "3 秒内没看到 walk/running 状态"

    def finish_walk(self):
        """零速 1.5 s 让摆动腿落地，然后停发：walk 以 cmd_vel lost 结束，机器人站着保持。"""
        self.holding = False
        self.cmd = (0.0, 0.0, 0.0)
        time.sleep(1.5)
        self.streaming = False
        if self.walk_thread is not None:
            self.walk_thread.join(timeout=2.0)

    def freeze(self, reason):
        """急停。walk 运行中：继续发零速（walk 不退出）+ 续 hold 租约 → 目标冻结在当前帧；
        回站姿中：续 hold 租约冻结 home。人确认后再松开。walk 已退出/反馈中断时冻结无效，只停发指令。"""
        walk_alive = self.streaming and self.walk_result is None
        if not (self.holding or walk_alive):
            say(f"\n  ■ 停止：{reason}")
            self.marker(kind="abort", name="停止", reason=reason, i=-1)
            self.finish_walk()
            return
        self.cmd = (0.0, 0.0, 0.0)
        self.holding = True
        self.marker(kind="abort", name="急停冻结", reason=reason, i=-1)
        say(f"\n  ■ 已冻结在当前姿态：{reason}")
        try:
            if self.tty:
                ask("    确认周围安全后按回车：" + ("让抬起的腿落地并结束本项" if walk_alive else "继续完成回站姿并结束本项"), "")
            else:
                time.sleep(3.0)
        except KeyboardInterrupt:
            pass
        self.finish_walk()
        if not walk_alive:
            time.sleep(3.0)                   # 松开租约后 home 继续回正

    # ---- 运行中检查 ----
    def joy_active(self):
        if self.joy is None or self.joy_base is None:
            return False
        axes, buttons = self.joy
        return any(buttons) or any(abs(a - b) > 0.5 for a, b in zip(axes, self.joy_base[0]))

    def user_abort(self):
        if self.joy_active():
            return "手柄有操作"
        if self.tty and select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            return "按了回车"
        return None

    def check_abort(self):
        if self.walk_result is not None:
            return f"walk 模式意外结束：{self.walk_result[1] or '无说明'}"
        now = time.monotonic()
        with self.lock:
            stale = [l for l in LEGS if now - self.fb_last[l] > FEEDBACK_STALE_S]
        if stale:
            return f"舵机反馈中断超过 {FEEDBACK_STALE_S:.1f} s：{stale}"
        return self.user_abort()

    def wait_enter_monitored(self, prompt):
        """组间暂停：等回车（s=跳过本组，q=结束本项），等待期间照样监视急停条件。"""
        say(prompt)
        while True:
            if self.walk_result is not None:
                return "abort", f"walk 模式意外结束：{self.walk_result[1]}"
            with self.lock:
                stale = [l for l in LEGS if time.monotonic() - self.fb_last[l] > FEEDBACK_STALE_S]
            if stale:
                return "abort", f"舵机反馈中断：{stale}"
            if self.joy_active():
                return "abort", "手柄有操作"
            if not self.tty:
                return "", ""
            if select.select([sys.stdin], [], [], 0.1)[0]:
                return sys.stdin.readline().strip().lower(), ""

    def run_segment(self, seg, k, n):
        self.marker(**{x: seg[x] for x in ("i", "group", "name", "kind", "vx", "vy", "wz", "dur")}, n=n)
        self.cmd = (seg["vx"], seg["vy"], seg["wz"])
        t0 = time.monotonic()
        while True:
            el = time.monotonic() - t0
            if el >= seg["dur"]:
                return None
            reason = self.check_abort()
            if reason:
                return reason
            bar = int(20 * el / seg["dur"])
            label = seg["name"] if seg["kind"] != "rest" else "  停"
            sys.stdout.write(f"\r  [{k + 1:2d}/{n}] {label:<22} {'▓' * bar}{'░' * (20 - bar)} {seg['dur'] - el:4.1f}s   ")
            sys.stdout.flush()
            time.sleep(0.1)

    def run_mode(self, mode, plan, session, notes):
        bag = os.path.join(session, f"{mode}.bag")
        meta = dict(mode=mode, level=self.args.level, max_speed=self.args.max_speed, plan=plan,
                    started=time.time(), host=socket.gethostname(), **notes)
        meta.update(git_info())
        hr(f"开始 {MODE_TEXT[mode]['title']}")
        say(f"  ① 开始录包：{bag}")
        if not self.start_bag(bag):
            say("  ✗ rosbag 没能订阅到全部话题，放弃本项。日志：" + bag + ".log")
            self.stop_bag(bag)
            return None
        self.marker(kind="prep", name="准备", i=-1)
        abort, done = None, []
        try:
            say("  ② 回站姿（约 3 秒；夹爪会先张开）")
            ok, msg = self.go_home()
            if not ok:
                abort = f"回站姿没完成：{msg}"
                raise RuntimeError
            say("  ③ 进入 walk 模式")
            ok, msg = self.start_walk()
            if not ok:
                abort = f"walk 没能启动：{msg}"
                raise RuntimeError
            say("  ④ 自动按计划行走。急停：回车 / Ctrl-C / 手柄任意键\n")
            n = len(plan)
            last_group, skip_group = None, None
            for k, seg in enumerate(plan):
                if seg["group"] == skip_group:
                    continue
                if (mode == "load" and seg["kind"] == "move" and last_group not in (None, seg["group"])
                        and not self.args.no_pause):
                    self.cmd = (0.0, 0.0, 0.0)
                    a, why = self.wait_enter_monitored(
                        f"\n  下一组「{seg['group']}」。机器人原地站着；要挪位置就双手托起整机平移再放下（不要推）。\n"
                        "  回车继续 / s 回车跳过本组 / q 回车结束本项：")
                    if a == "abort":
                        abort = why
                        break
                    if a == "q":
                        break
                    if a == "s":
                        skip_group = seg["group"]
                        continue
                if seg["kind"] == "move":
                    last_group = seg["group"]
                t_start = time.time()
                reason = self.run_segment(seg, k, n)
                done.append(dict(i=seg["i"], name=seg["name"], kind=seg["kind"], t0=t_start, t1=time.time()))
                if reason:
                    abort = reason
                    break
        except KeyboardInterrupt:
            abort = "按了 Ctrl-C"
        except RuntimeError:
            pass
        say("")
        try:
            if abort and (self.streaming or self.holding):
                self.freeze(abort)
            else:
                if abort:
                    say(f"  ■ 停止：{abort}")
                self.marker(kind="end", name="结束", i=-1)
                if self.streaming:
                    say("  ⑤ 停步落腿")
                    self.finish_walk()
            time.sleep(0.5)
        finally:
            self.holding = False
            self.stop_bag(bag)
        self.completed = abort is None
        meta.update(finished=time.time(), done=done, abort_reason=abort)
        with open(os.path.join(session, f"{mode}_meta.json"), "w") as f:
            json.dump(meta, f, ensure_ascii=False, indent=1, default=str)
        size = os.path.getsize(bag) / 1e6 if os.path.exists(bag) else 0
        say(f"  ✓ 本项结束：完成 {sum(1 for d in done if d['kind'] == 'move')} 个运动段，包 {size:.1f} MB")
        return bag if os.path.exists(bag) else None


def git_info():
    here = os.path.dirname(os.path.realpath(__file__))
    try:
        rev = subprocess.check_output(["git", "-C", here, "rev-parse", "--short", "HEAD"], stderr=subprocess.DEVNULL).decode().strip()
        dirty = subprocess.call(["git", "-C", here, "diff", "--quiet", "HEAD", "--", "."], stderr=subprocess.DEVNULL) != 0
        return dict(git=rev + (" (有未提交改动)" if dirty else ""))
    except Exception:  # noqa: BLE001
        return {}


def mode_brief(mode, plan):
    t = MODE_TEXT[mode]
    hr(t["title"])
    say(f"  目的：{t['why']}")
    say("  请你做：")
    for i, s in enumerate(t["setup"], 1):
        say(f"    {i}. {s}")
    info = plan_summary(plan)
    if mode == "load":
        say(f"    → 留出空地：前后各 ≥ {info['reach_x'] + 0.4:.1f} m，左右各 ≥ {info['reach_y'] + 0.4:.1f} m。")
    say("  我来做：录包 → 回站姿 → 进入 walk → 按下面的计划自动行走 → 停步 → 存包。")
    print_plan(plan)


def ask_notes(mode):
    say("  记录两句（直接回车跳过）：")
    notes = dict(battery_v=ask("    电池电压（V，万用表读数）", ""))
    notes["note"] = ask("    备注（地面材质、负重、哪条腿有异响等）", "")
    return notes


def analyze(bags, session, plots):
    hr("分析")
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    try:
        import motion_diag_analyze as mda
        res = mda.run(bags, os.path.join(session, "report"), plots=plots)
        if res:
            mda.print_brief(res)
    except Exception as e:  # noqa: BLE001
        say(f"分析出错（包已保存，可离线重跑）：{e}")
        say(f"  ./motion_diag.sh --analyze {session}")


def main():
    ap = argparse.ArgumentParser(description="实机运动诊断：自动起控制链 + 多方向速度测试 + 录包 + 分析",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--mode", choices=["noload", "load", "both"], help="空载 / 负载 / 两项都做（不给就交互选择）")
    ap.add_argument("--level", choices=["quick", "full"], help="quick ≈2 分钟/项 / full ≈4 分钟/项（不给就交互选择）")
    ap.add_argument("--max-speed", type=float, default=GAIT_FOOT_SPEED, help="最高平移速度 m/s（默认 0.20 = 步态上限）")
    ap.add_argument("--move-time", type=float, default=5.0, help="每个运动段秒数（默认 5）")
    ap.add_argument("--rest-time", type=float, default=2.0, help="段间停顿秒数（默认 2）")
    ap.add_argument("--out", default=DEFAULT_OUT, help="输出根目录（默认 ~/motion_diag）")
    ap.add_argument("--voltage-read", action="store_true", help="舵机节点每圈多读一个舵机电压（会占一点总线时间）")
    ap.add_argument("--launch-arg", action="append", default=[], help="额外传给 control_only.launch 的参数，可重复，如 servo_rate_hz:=25")
    ap.add_argument("--no-pause", action="store_true", help="负载测试组与组之间不暂停")
    ap.add_argument("--no-analyze", action="store_true", help="录完不自动分析")
    ap.add_argument("--no-plots", action="store_true", help="分析时不画图")
    ap.add_argument("--dry-run", action="store_true", help="只打印测试计划")
    ap.add_argument("--analyze", metavar="DIR", help="只分析已有结果目录")
    args = ap.parse_args()

    hr("六足实机运动诊断")
    say("自动让机器人做 前后 / 左右 / 斜向 / 原地转 / 组合 行走，空载、负载各录一个 rosbag：")
    say("18 关节目标与反馈、舵机节点频率与读失败、控制帧率、截断、延迟、IMU、模式状态和全部日志。")
    say("你只需要：按提示摆放机器人、回车。控制链由我启动和关闭。")

    if args.analyze:
        analyze([args.analyze], args.analyze, not args.no_plots)
        return
    args.max_speed = min(args.max_speed, GAIT_FOOT_SPEED)
    if args.dry_run:
        for lv in ([args.level] if args.level else ["quick", "full"]):
            hr(f"计划 {lv}")
            print_plan(build_plan(lv, args.max_speed, args.move_time, args.rest_time))
        return
    try:
        import rosgraph  # noqa: F401
        import rospy  # noqa: F401
        from grasp_hexapod_msgs.srv import SwitchMode  # noqa: F401
    except ImportError as e:
        say(f"\n✗ ROS 环境没加载（{e}）。请在工作空间根目录用 ./motion_diag.sh 启动。")
        sys.exit(1)
    if shutil.which("rosbag") is None:
        say("\n✗ 找不到 rosbag 命令。请用 ./motion_diag.sh 启动。")
        sys.exit(1)

    if not args.mode:
        say("\n做哪一项？  1 = 空载（架空）  2 = 负载（落地）  3 = 两项都做（先空载，推荐）")
        args.mode = {"1": "noload", "2": "load", "3": "both"}[ask("选择", "3", choices=["1", "2", "3"])]
    if not args.level:
        say("测试长度？  q = 快速（每方向 2 档速度，约 2 分钟/项）  f = 完整（4 档，约 4 分钟/项）")
        args.level = {"q": "quick", "f": "full"}[ask("选择", "f", choices=["q", "f"])]
    modes = ["noload", "load"] if args.mode == "both" else [args.mode]
    plan = build_plan(args.level, args.max_speed, args.move_time, args.rest_time)
    session = os.path.join(args.out, datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(session, exist_ok=True)
    say(f"\n本次结果目录：{session}")

    stack, bags = None, []
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    signal.signal(signal.SIGHUP, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        for idx, mode in enumerate(modes):
            mode_brief(mode, plan)
            if idx == 0:
                ask("\n  按上面摆好机器人后回车，我来启动控制链并自检（舵机刚启动时不上力，腿是软的）", "")
                stack = bring_up(args, session)
                diag = MotionDiag(args)
                hr("预检")
                problems, info = diag.preflight()
                with open(os.path.join(session, "preflight.json"), "w") as f:
                    json.dump(info, f, ensure_ascii=False, indent=1, default=str)
                if problems:
                    say("\n预检没通过，按上面 ✗ 的提示处理后重新运行。")
                    return
                plan = build_plan(args.level, args.max_speed, args.move_time, args.rest_time)
            else:
                if diag.completed:
                    say("\n  空载做完了，机器人保持站姿（舵机上力）。现在双手托起整机，从支架上取下，平放到地面空地中间。")
                else:
                    say("\n  空载没有正常做完。先看机器人现在的姿态和是否上力（腿软 = 没上力），确认安全后再取下放到地面；"
                        "开始负载测试时程序会先回站姿。")
            notes = ask_notes(mode)
            a = ask(f"\n  准备好了输入 y 开始「{MODE_TEXT[mode]['title']}」，s 跳过，q 退出", "", choices=["y", "s", "q"])
            if a == "q":
                break
            if a == "s":
                continue
            bag = diag.run_mode(mode, plan, session, notes)
            if bag:
                bags.append(bag)
    except KeyboardInterrupt:
        say("\n  中断。")
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)      # 收尾期间不被二次信号打断，避免留下锁串口的舵机节点
        if stack is not None:
            say("\n  关闭控制链（舵机不卸力，机器人保持当前姿态；之后要卸力请关电源）…")
            stack.stop()
    if bags and not args.no_analyze:
        analyze(bags, session, not args.no_plots)
    say(f"\n全部结果在 {session}：把整个目录拷回来交给 Claude 分析即可。")


if __name__ == "__main__":
    main()
