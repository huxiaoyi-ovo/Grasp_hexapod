#!/usr/bin/env python3
"""伪硬件端到端：run_real_cpp + 伪舵机(3帧延迟 + 2.5rad/s限速) + /joy 注入。
场景 a 正常行走无误报；b rm 膝卡死触发失步并冻结，A/X 不能恢复；c 解除后 B 回站再走；
d 再次失步 -> 按 B 回正中途（B 后 0.3 s）发 BT walk：回正完成前 BT walk 不得启动（不打断回正），完成后才启动。

用法（需先 ./build_release.sh --pkg grasp_hexapod_control；用系统 python，conda 没有 rospkg）：
    /usr/bin/python3 src/grasp_hexapod_control/bench/e2e_walk_fault.py [工作目录]
工作目录默认新建临时目录，存放 roscore/节点日志；roscore 用独立端口 11391。"""
import os, pathlib, subprocess, sys, tempfile, time, signal, collections
import numpy as np

REPO = pathlib.Path(__file__).resolve().parents[3]
SCR = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="e2e_walk_fault_")
os.makedirs(SCR, exist_ok=True)
PORT = 11391
env = dict(os.environ)
env["ROS_MASTER_URI"] = f"http://localhost:{PORT}"
env["ROS_HOME"] = f"{SCR}/ros_home"
env["ROS_LOG_DIR"] = f"{SCR}/ros_log"
os.makedirs(env["ROS_HOME"], exist_ok=True)
os.makedirs(env["ROS_LOG_DIR"], exist_ok=True)
os.environ.update(env)

NODE_LOG = f"{SCR}/node.log"
core = subprocess.Popen(["bash", "-c", "source /opt/ros/noetic/setup.bash && exec roscore -p %d" % PORT],
                        stdout=open(f"{SCR}/roscore.log", "w"), stderr=subprocess.STDOUT, env=env,
                        preexec_fn=os.setsid)
time.sleep(4)
node = subprocess.Popen(
    ["bash", "-c",
     f"source /opt/ros/noetic/setup.bash && source {REPO}/devel/setup.bash && "
     "exec stdbuf -oL -eL rosrun grasp_hexapod_control run_real_cpp _enable_real_dock:=false "
     "_dock_system_config:=/nonexistent.yaml"],
    stdout=open(NODE_LOG, "w"), stderr=subprocess.STDOUT, env=env, preexec_fn=os.setsid)

sys.path.insert(0, "/opt/ros/noetic/lib/python3/dist-packages")
sys.path.insert(0, f"{REPO}/devel/lib/python3/dist-packages")
import threading
import rospy
from grasp_hexapod_msgs.msg import RemoteCmd
from grasp_hexapod_msgs.srv import SwitchMode
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64MultiArray

rospy.init_node("fake_hardware_walkfault", disable_signals=True)
LEGS = ("lb", "lf", "lm", "rb", "rf", "rm")
DT = 1 / 30.0
DELAY = 3
VMAX = 2.5 * DT
pos = np.full((6, 3), 0.02)
cmd_hist = collections.deque([pos.copy() for _ in range(DELAY + 1)], maxlen=DELAY + 1)
latest_des = np.full((6, 3), np.nan)
des_log = []  # (t, array)
pos_pubs = {l: rospy.Publisher(f"/{l}_pos", JointState, queue_size=1) for l in LEGS}

def cb(i, msg):
    assert len(msg.data) == 10
    latest_des[i] = msg.data[1:4]
for i, l in enumerate(LEGS):
    rospy.Subscriber(f"/{l}_des", Float64MultiArray, lambda m, i=i: cb(i, m), queue_size=1)
joy_pub = rospy.Publisher("/joy", Joy, queue_size=1)
remote_pub = rospy.Publisher("/grasp_hexapod/remote_cmd", RemoteCmd, queue_size=1)
remote_mode = None  # 非 None 时每帧发布遥控语义命令（BT walk 靠它保持，否则 walk 立即收尾）

stuck = False
stuck_val = None
axes = [0.0] * 8
buttons = [0] * 11
press = {}  # button -> remaining ticks

def log_text():
    return open(NODE_LOG, errors="replace").read()

def tick():
    global pos
    t0 = time.time()
    # servo model
    if not np.isnan(latest_des).any():
        cmd_hist.append(latest_des.copy())
    target = cmd_hist[0]
    pos = pos + np.clip(target - pos, -VMAX, VMAX)
    for i, l in enumerate(LEGS):
        m = JointState()
        m.header.stamp = rospy.Time.now()
        p = pos[i].copy()
        if stuck and l == "rm":
            p[1] = stuck_val
        m.position = list(p)
        pos_pubs[l].publish(m)
    j = Joy()
    j.header.stamp = rospy.Time.now()
    b = list(buttons)
    for k in list(press):
        b[k] = 1
        press[k] -= 1
        if press[k] <= 0:
            del press[k]
    j.axes = list(axes)
    j.buttons = b
    joy_pub.publish(j)
    if remote_mode is not None:
        r = RemoteCmd()
        r.mode = remote_mode
        remote_pub.publish(r)
    des_log.append((time.time(), latest_des.copy()))
    dt = DT - (time.time() - t0)
    if dt > 0:
        time.sleep(dt)

def run(seconds):
    n = int(seconds / DT)
    for _ in range(n):
        tick()

def wait_log(substr, count, timeout):
    t_end = time.time() + timeout
    while time.time() < t_end:
        tick()
        if log_text().count(substr) >= count:
            return True
    return False

def span_since(t_start, legs=None):
    arr = np.array([d for (t, d) in des_log if t >= t_start and not np.isnan(d).any()])
    if len(arr) < 2:
        return 0.0
    return float((arr.max(axis=0) - arr.min(axis=0)).max())

results = {}
def check(name, ok, detail=""):
    results[name] = ok
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)

try:
    run(2.0)  # 反馈建立
    press[1] = 3
    ok = wait_log("Stand initialization complete", 1, 20)
    check("a0 stand init complete after B", ok)
    run(0.5)
    press[0] = 3
    run(0.5)
    check("a1 Motion enabled", "Motion enabled" in log_text())
    t0 = time.time()
    axes[1] = 1.0; run(4.0)
    sp = span_since(t0); check("a2 forward 4s des changes", sp > 0.05, f"span={sp:.3f}rad")
    t1 = time.time(); axes[1] = 0.0; axes[0] = 1.0; run(4.0)
    sp = span_since(t1); check("a3 strafe 4s des changes", sp > 0.05, f"span={sp:.3f}rad")
    t2 = time.time(); axes[0] = 0.0; axes[3] = 1.0; run(3.0)
    sp = span_since(t2); check("a4 yaw 3s des changes", sp > 0.05, f"span={sp:.3f}rad")
    axes[3] = 0.0; run(2.0)
    check("a5 no tracking fault in scenario a", "Walk tracking fault" not in log_text())

    # b: rm knee stuck while walking forward
    axes[1] = 1.0
    stuck_val = pos[5][1].copy(); stuck = True
    tb = time.time()
    ok = wait_log("Walk tracking fault", 1, 3.0)
    check("b1 fault ERROR within 3s", ok, f"after {time.time()-tb:.2f}s")
    run(0.5)
    tf = time.time()
    run(1.0)
    sp = span_since(tf); check("b2 des frozen after fault", sp < 1e-9, f"span={sp:.2e}")
    axes[1] = 0.0
    n_before = log_text().count("walk tracking fault latched")
    press[0] = 3
    t_a = time.time()
    run(1.5)
    sp = span_since(t_a)
    check("b3 A rejected (latched warn) and des frozen",
          log_text().count("walk tracking fault latched") > n_before and sp < 1e-9, f"span={sp:.2e}")
    run(2.5)  # 越过 ROS_WARN_THROTTLE(2.0)
    n_before = log_text().count("walk tracking fault latched")
    n_climb = log_text().lower().count("climb")
    press[2] = 3
    t_x = time.time()
    run(1.5)
    sp = span_since(t_x)
    check("b3x X (climb) rejected while latched and des frozen",
          log_text().count("walk tracking fault latched") > n_before and sp < 1e-9
          and log_text().lower().count("climb") == n_climb, f"span={sp:.2e}")
    check("b4 ERROR logged once", log_text().count("Walk tracking fault") == 1,
          f"count={log_text().count('Walk tracking fault')}")

    # c: release, B, A, forward 2s
    stuck = False
    n_init = log_text().count("Stand initialization complete")
    press[1] = 3
    ok = wait_log("Stand initialization complete", n_init + 1, 20)
    check("c1 stand init complete after B", ok)
    run(0.5)
    n_en = log_text().count("Motion enabled")
    press[0] = 3
    run(0.5)
    check("c2 A accepted (Motion enabled)", log_text().count("Motion enabled") > n_en)
    tc = time.time()
    axes[1] = 1.0; run(2.0)
    sp = span_since(tc); check("c3 forward 2s des changes", sp > 0.05, f"span={sp:.3f}rad")
    axes[1] = 0.0; run(0.5)
    check("c4 no new fault", log_text().count("Walk tracking fault") == 1)

    # d: 再次失步 -> 解除卡死 -> B 回正；回正中途（B 后 0.3 s）发 BT walk。
    # 判据：BT walk 若在回正中启动（修复前），状态变 Running，回正在 Running 分支里走完，
    # 不会再打印 "Stand initialization complete"；修复后请求保持 started=false，回正完成
    # （该日志出现）后下一帧才启动。启动后再用摇杆前推，目标变化即证明 walk 在跑。
    axes[1] = 1.0
    stuck_val = pos[5][1].copy(); stuck = True
    ok = wait_log("Walk tracking fault", 2, 3.0)
    check("d1 second fault", ok)
    axes[1] = 0.0
    run(0.5)
    stuck = False
    n_init = log_text().count("Stand initialization complete")
    press[1] = 3
    run(0.3)
    bt_out = {}
    def call_walk():
        try:
            rospy.wait_for_service("/grasp_hexapod/switch_mode", timeout=5.0)
            resp = rospy.ServiceProxy("/grasp_hexapod/switch_mode", SwitchMode)("walk")
            bt_out["resp"] = (resp.success, resp.message)
        except Exception as exc:  # noqa: BLE001
            bt_out["err"] = repr(exc)
    # 先不发遥控 walk：延迟中的（未启动）请求不得被终态判断提前收尾（回归锁定）。
    bt_thread = threading.Thread(target=call_walk, daemon=True)
    bt_thread.start()
    run(0.3)
    check("d2 BT walk called mid-reset stays pending without remote walk",
          log_text().count("Stand initialization complete") == n_init and bt_thread.is_alive(),
          f"{bt_out}")
    remote_mode = "walk"  # 回正仍在进行（2.5 s），开始保持遥控 walk
    ok = wait_log("Stand initialization complete", n_init + 1, 20)
    check("d3 reset completes despite BT walk request", ok)
    check("d3b BT walk still pending (service blocking), no new fault",
          bt_thread.is_alive() and log_text().count("Walk tracking fault") == 2)
    run(0.5)
    td = time.time()
    axes[1] = 1.0; run(2.0)
    sp = span_since(td)
    check("d4 BT walk started after reset (forward moves des)", sp > 0.05 and bt_thread.is_alive(),
          f"span={sp:.3f}rad")
    axes[1] = 0.0
    remote_mode = "idle"
    run(1.0)
    bt_thread.join(timeout=3.0)
    check("d5 BT walk ended by remote idle", not bt_thread.is_alive() and bt_out.get("resp", (False,))[0],
          f"{bt_out}")
    check("d6 no latched-warn spam / no extra fault", log_text().count("Walk tracking fault") == 2)
finally:
    time.sleep(0.3)
    for p in (node, core):
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
        except Exception:
            pass
    time.sleep(1.5)
    for p in (node, core):
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except Exception:
            pass
ok_all = bool(results) and all(results.values())
print("SUMMARY", "ALL PASS" if ok_all else "FAILURES", results)
print("logs:", SCR)
sys.exit(0 if ok_all else 1)
