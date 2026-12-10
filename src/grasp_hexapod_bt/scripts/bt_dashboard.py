#!/usr/bin/env python3
"""行为树 Web 实时看板 v3：完整树可视化 + 模式控制 + 模拟注入 + LoRa 地面站仿真
+ 相机 MJPEG 推流（压缩直通 / 转码 / Tag 框图）。

单进程 ThreadingHTTPServer（默认 0.0.0.0:8080，参数 ~port/~host），页面
自包含（无 rosbridge / 无外部 CDN，离线可用），1s 轮询 /state.json，载荷
未变不重渲染。本节点**不再依赖 sim_manual**，模拟发布/模式服务调用全部
自持。

页签：
    主控台      同屏四合一（/remote 滚动定位到远端链路面板）：
                左侧行为树完整树（订阅 /grasp_hexapod/bt_state，无数据时显示
                静态完整树模板灰显，运行时 import hexapod_bt 生成主链+遥控
                测试链全节点结构，失败回退内嵌 JSON 副本；颜色 SUCCESS 绿 /
                FAILURE 红 / RUNNING 蓝呼吸灯 / 当前节点青色描边 / INVALID
                灰暗，活跃路径高亮）。
                右侧单列控制栏：
                  控制列：模式控制（直接调 /grasp_hexapod/switch_mode 7 模式
                    + /grasp_hexapod/gripper_act，抢占式仲裁，行为树/遥控
                    模式下均可手动切换）；模拟模式服务（可选托管
                    switch_mode：**不立刻完成**——每次调用固定等待 N 秒
                    （默认 5s，~sim_mode_delay / 页面可调）后返回完成，
                    不同模式互相抢占；真实执行端在跑时占用探测拒绝开启）；
                    模拟注入开关（可选周期发布通过
                    状态自检：传感器自检 -> /grasp_hexapod/sensor_health
                    2Hz 全在线+编码器帧、落地确认 -> encoder_state
                    landed=true、RTK 精准 -> /fix 对角 0.01；一次性按钮：
                    确认落地/未落地/RTK 良好/超限/分路异常。与真实驱动
                    同话题，仅仿真/调试用）。
                  远端列（LoRa 地面站仿真）：PTY 虚拟串口（默认，pty.openpty()
                    建虚拟串口对，本节点持 master，真实 lora_node 从 slave
                    收发，命令组帧 "CMD,HEX,<OP>,NOW*CK\r\n" 字节和 mod 256
                    校验，完整走真实串口协议，不影响真实 lora_node）/话题
                    直发（备选，勿与真实 lora_node 同启）/自动手动放行
                    （手动=按 active_phase 点亮命令按钮等待点击；自动=收到
                    状态反馈后 2s 自动发送当前步骤放行命令，每阶段一次）+
                    机器人状态（bt_state 阶段/任务 + STA 回传历史）。
    虚拟手柄    原始帧发布 /joy（sensor_msgs/Joy，与实体手柄同话题同格式，
                axes[8]/buttons[11]），语义转换仍在 remote_control*。
    相机        彩色 / Tag 标注图来源切换；原画 / 标准 / 流畅画质；
                2/5/8/15 fps；优先 compressed 直通，静默或无发布者回退 raw。
                页面支持 #bt/#joy 及 #tree/#modes/#lora/#sim 深链。

页首常驻：资源监测 chips——整机 CPU/内存/温度/磁盘 + 看板进程自身
CPU/RSS，1s 采样纯读 /proc 与 /sys（无 psutil 依赖，离线可用），悬浮
显示明细与近 1 分钟走势；走独立 /sys.json 端点，不打断 state.json
版本缓存（载荷未变不重渲染的设计保持不变）。

接口：
    GET  /            页面（主控台）
    GET  /remote      同一页面，滚动定位到远端链路面板
    GET  /state.json  全量快照 JSON（bt/sim/mode/lora/remote + server_now）
    GET  /sys.json    资源 + camera 实时状态（来源/画质/帧率/实测 fps/带宽）
    GET  /joy.json    手柄链路状态
    POST /mode        {"mode":"climb"}            -> switch_mode 服务
    POST /gripper     {"action":"open"}           -> gripper_act 服务
    POST /sim         {"toggle":"sensors"} | {"once":"landed"|...}
    POST /lora_tx     {"op":"DEPLOY"}             -> 经当前链路发 LoRa 命令
    POST /lora_cfg    {"mode":"pty"|"topic"|"off"} | {"spawn":true|false}
    POST /camera_cfg  {"source":"tag"} | {"fps":8} | {"quality":"std"}
    POST /joy         {"axes":[...],"buttons":[...]} 即时发布 /joy

用法：
    rosrun grasp_hexapod_bt bt_dashboard.py                      # 默认 8080，PTY 自动开
    rosrun grasp_hexapod_bt bt_dashboard.py _port:=9000 _lora_mode:=topic
    rosrun grasp_hexapod_bt bt_dashboard.py _camera_quality:=raw _tag_image_topic:=/xiaolan/tag_detections_image
    python3 bt_dashboard.py --selftest                           # 离线自检（不依赖 ROS）

性能设计：/state.json 按版本号缓存（任何子状态变化才重新序列化），HTTP
keep-alive 复用连接；2s 倒计时由后端 fire_at 时间戳 + 前端时钟偏移推算，
不增加轮询频率。
"""

import argparse
import collections
import json
import os
import pty
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ---------------------------------------------------------------------------
# 常量（话题/服务/口径与 run_real_bt.py、lora_node.py、sim_manual.py 一致）
# ---------------------------------------------------------------------------
BT_STATE_TOPIC = "/grasp_hexapod/bt_state"
LORA_COMMAND_TOPIC = "/lora/command"
LORA_STATUS_TOPIC = "/lora/status"
SENSOR_HEALTH_TOPIC = "/grasp_hexapod/sensor_health"
ENCODER_TOPIC = "/grasp_hexapod/encoder_state"
FIX_TOPIC = "/fix"
REMOTE_CMD_TOPIC = "/grasp_hexapod/remote_cmd"
JOY_TOPIC = "/joy"                  # 虚拟手柄与实体手柄同话题
SWITCH_MODE_SERVICE = "/grasp_hexapod/switch_mode"
GRIPPER_SERVICE = "/grasp_hexapod/gripper_act"

SENSOR_NAMES = ("imu", "gps", "rtk", "servo", "stereo", "mono")
BT_STALE_S = 5.0                    # bt_state 超时 -> 未连接横幅（树转灰显）
JOY_STALE_S = 1.0                   # 手柄页停报 -> watchdog 补发全零帧（松手）
LORA_OPS = ("RECOVER", "RELEASE", "DEPLOY", "HOIST_DONE", "HOME", "ABORT",
            "PAUSE", "RESUME", "BOGUS")
AUTO_DELAY_S = 2.0                  # 自动模式：状态反馈后延迟发送秒数

MODE_DEFS = [                       # 模式控制页按钮（label 用 hexapod_bt 口径）
    {"mode": "home", "label": "回到初始姿态", "full": "回到初始姿态(含复位)"},
    {"mode": "walk", "label": "行走", "full": "行走(连续)"},
    {"mode": "climb", "label": "攀爬", "full": "攀爬到小蓝上"},
    {"mode": "dock", "label": "对接夹紧", "full": "对接夹紧(圆环导引+抬腿+夹爪)"},
    {"mode": "spin_search", "label": "自转搜索", "full": "自转搜索小蓝"},
    {"mode": "release", "label": "释放小蓝", "full": "释放小蓝(夹爪open)"},
    {"mode": "approach", "label": "接近导航", "full": "接近导航到攀爬点(RTK粗导航+tag精导航)"},
]

REMOTE_CMDS = [                     # 远端控制台命令按钮
    {"op": "RECOVER", "label": "回收任务", "desc": "CMD,HEX,RECOVER 放行 WaitTaskCommand，开始抓取回收任务"},
    {"op": "RELEASE", "label": "释放任务", "desc": "CMD,HEX,RELEASE 放行 WaitTaskCommand，开始释放小蓝任务"},
    {"op": "DEPLOY", "label": "下放开始", "desc": "CMD,HEX,DEPLOY 放行 WaitDeployment（绞盘下放门）"},
    {"op": "HOIST_DONE", "label": "拉升完成", "desc": "CMD,HEX,HOIST_DONE 放行 WaitWinchHoisted（回收完成门）"},
    {"op": "HOME", "label": "恢复初始", "desc": "CMD,HEX,HOME 放行 WaitHomeCmd（恢复初始姿态门）"},
    {"op": "PAUSE", "label": "暂停", "desc": "CMD,HEX,PAUSE 一级暂停：挂起任务停走等待（RESUME 可恢复）"},
    {"op": "RESUME", "label": "继续", "desc": "CMD,HEX,RESUME 解除一级暂停，任务从原阶段继续"},
    {"op": "ABORT", "label": "急停打断", "desc": "CMD,HEX,ABORT 二级打断：终止任务走失败回退（home 尽力 + FAILED）"},
]

# active_phase 前缀 -> 放行动作（channel: lora=LoRa 命令 / sim=模拟话题）。
# WaitTaskCommand 不自动发任务（由用户点 RECOVER/RELEASE 起任务）；
# "执行 " 前缀 = RunMode 阻塞在 switch_mode 服务，等待其自然返回。
PASS_MAP = [
    ("WaitTaskCommand", None, "等待地面任务命令（手动点 RECOVER / RELEASE 起任务）"),
    ("WaitSensorsReady", ("sim", "sensors_ok"), "注入全健康帧"),
    ("IsSensorDataOk", ("sim", "sensors_ok"), "注入全健康帧"),
    ("IsAbortRequested", None, "任务已打断：失败回退中（home 尽力 + 上报 FAILED），不可恢复"),
    ("WaitDeployment", ("lora", "DEPLOY"), "发送 DEPLOY"),
    ("IsLandingConfirmed", ("sim", "landed"), "注入确认落地"),
    ("WaitRtkPrecise", ("sim", "rtk_good"), "注入良好 /fix"),
    ("WaitWinchHoisted", ("lora", "HOIST_DONE"), "发送 HOIST_DONE"),
    ("WaitHomeCmd", ("lora", "HOME"), "发送 HOME"),
]

# 手动模式下 active_phase 前缀 -> 点亮的命令按钮 + 提示（ops 为空表示去模拟注入页）
SUGGEST_MAP = [
    ("WaitTaskCommand", ("RECOVER", "RELEASE"), "等待任务命令：选择 RECOVER(回收) 或 RELEASE(释放)"),
    ("WaitDeployment", ("DEPLOY",), "等待绞盘下放：发送 DEPLOY 放行"),
    ("WaitWinchHoisted", ("HOIST_DONE",), "等待绞盘回收完成：发送 HOIST_DONE 放行"),
    ("WaitHomeCmd", ("HOME",), "等待恢复初始命令：发送 HOME 放行"),
    ("任务暂停监护", ("RESUME",), "任务暂停中：发送 RESUME 从原阶段继续（ABORT 则终止任务）"),
    ("IsLandingConfirmed", (), "等待落地确认：到「模拟注入」页点确认落地，或开自动模式"),
    ("WaitRtkPrecise", (), "等待 RTK 精准：到「模拟注入」页开 RTK 精准，或开自动模式"),
    ("WaitSensorsReady", (), "等待传感器上线：到「模拟注入」页开传感器自检，或开自动模式"),
    ("IsSensorDataOk", (), "传感器数据异常：到「模拟注入」页恢复健康帧，或开自动模式"),
]


def resolve_pass(phase):
    """active_phase -> (channel, value, label)；无可放行动作时 channel=None。"""
    if not phase:
        return None, None, "未收到行为树数据"
    for prefix, act, label in PASS_MAP:
        if phase.startswith(prefix):
            if act is None:
                return None, None, label
            return act[0], act[1], label
    if phase.startswith("执行 "):
        return None, None, "模式执行中：等待 switch_mode 服务返回（可在模式控制页手动切换/抢占）"
    return None, None, "当前阶段无需放行: {}".format(phase)


def suggest_for_phase(phase):
    """active_phase -> 手动模式建议 {ops, hint}；无建议返回 None。"""
    if not phase:
        return None
    for prefix, ops, hint in SUGGEST_MAP:
        if phase.startswith(prefix):
            return {"ops": list(ops), "hint": hint}
    if phase.startswith("执行 "):
        return {"ops": [], "hint": "模式执行中：等待 switch_mode 服务返回"}
    return None


class SimModeService:
    """模拟 switch_mode 提供者：请求后**固定延迟**再返回完成（不立刻完成）。

    - 完成时刻 = 请求时刻 + delay_s（默认 5s，可随时调整，对新请求生效）。
    - 新模式请求抢占执行中的模式：旧请求按失败返回（与真实模式服务
      抢占语义一致）。
    开启前探测服务占用：已被真实执行端 / sim_feedback / sim_manual 提供时
    拒绝开启。_on_switch 返回 (success, message)，由 factory 适配为服务响应。
    """

    def __init__(self, log=None, notify=None, now=time.time, delay_s=5.0,
                 service_factory=None, service_name=SWITCH_MODE_SERVICE):
        self._log = log or LogBuf()
        self._notify = notify or (lambda: None)
        self._now = now
        self._factory = service_factory
        self._service_name = service_name
        self._lock = threading.Lock()
        self.enabled = False
        self.delay_s = float(delay_s)
        self._svc = None
        self._gen = 0
        self.current = None            # {"mode","deadline","gen"}
        self._probe_cache = (0.0, None)

    # ---- 开关 ----
    def set_enabled(self, on):
        on = bool(on)
        if on == self.enabled:
            return True, "模拟模式服务已是{}".format("开启" if on else "关闭")
        if on:
            if self._factory is None:
                return False, "ROS 服务不可用（未在 ROS 环境运行？）"
            if self._probe_occupied():
                return False, ("switch_mode 已被其他节点提供"
                               "（真实执行端/sim_feedback/sim_manual），"
                               "先停它再开启模拟模式服务")
            self._svc = self._factory(self._on_switch)
            self.enabled = True
            self._log.add(True, "模拟模式服务已开启：switch_mode 请求后固定"
                                "等待 {:.0f}s 再返回完成".format(self.delay_s))
        else:
            self.enabled = False
            if self._svc is not None:
                try:
                    self._svc.shutdown("sim mode off")
                except Exception:  # noqa: BLE001
                    pass
                self._svc = None
            with self._lock:
                self.current = None        # 等待中的请求按抢占失败返回
            self._log.add(True, "模拟模式服务已关闭")
        self._notify()
        return True, "模拟模式服务已{}".format("开启" if on else "关闭")

    def set_delay(self, delay_s):
        try:
            delay = max(0.0, float(delay_s))
        except (TypeError, ValueError):
            return False, "延迟须为数值（秒）"
        with self._lock:
            self.delay_s = delay
        self._log.add(True, "模拟模式延迟已设为 {:.0f}s（对新请求生效）".format(
            delay))
        self._notify()
        return True, "模拟模式延迟已设为 {:.0f}s（对新请求生效）".format(delay)

    def _probe_occupied(self):
        now_t = self._now()
        cached_t, cached = self._probe_cache
        if now_t - cached_t < 5.0 and cached is not None:
            return cached
        occupied = False
        try:
            import rosgraph.masterapi
            master = rosgraph.masterapi.Master("bt_dash_probe")
            occupied = any(name == self._service_name
                           for name, _ in master.getSystemState()[2])
        except Exception:  # noqa: BLE001 —— 无 master 时视为未占用（factory 已判空）
            occupied = False
        self._probe_cache = (now_t, occupied)
        return occupied

    # ---- 服务处理（阻塞） ----
    def _on_switch(self, req):
        mode = (req.target_mode or "").strip()
        with self._lock:
            self._gen += 1
            gen = self._gen
            preempted = self.current["mode"] if self.current else None
            deadline = self._now() + self.delay_s
            self.current = {"mode": mode, "deadline": deadline, "gen": gen}
        self._notify()
        if preempted:
            self._log.add(True, "模拟模式 {} 被抢占（新请求 {}）".format(
                preempted, mode))
        while True:
            time.sleep(0.05)
            with self._lock:
                cur = self.current
                if cur is None or cur["gen"] != gen:
                    return False, "模式 {} 被抢占".format(mode)
                if self._now() >= cur["deadline"]:
                    self.current = None
                    break
        self._notify()
        self._log.add(True, "模拟模式 {} 完成（等待 {:.0f}s）".format(
            mode, self.delay_s))
        return True, "模拟完成: {}（等待 {:.0f}s）".format(mode, self.delay_s)

    def view(self):
        with self._lock:
            cur = ({"mode": self.current["mode"],
                    "deadline": self.current["deadline"]}
                   if self.current else None)
            return {"on": self.enabled, "delay_s": self.delay_s,
                    "current": cur}


# ---------------------------------------------------------------------------
# LoRa 线协议编解码（与 src/reference/lora/scripts/lora_node.py 完全同款）
# ---------------------------------------------------------------------------
class LoRaCodec:
    """串口帧编解码：'<body>*CK\\r\\n'，CK = body 字节和 mod 256 两位大写十六进制。"""

    def __init__(self, enable_checksum=True):
        self.enable_checksum = bool(enable_checksum)
        self.buf = bytearray()
        self.dropped = 0
        self.lines = 0

    @staticmethod
    def checksum(body):
        total = 0
        for byte in body:
            total = (total + byte) % 256
        return "{:02X}".format(total)

    @staticmethod
    def build_frame(body):
        text = body if isinstance(body, str) else body.decode("utf-8", "ignore")
        return "{}*{}\r\n".format(
            text, LoRaCodec.checksum(text.encode("utf-8"))).encode("utf-8")

    def feed(self, chunk):
        """喂入一块字节，返回本次解出的净帧列表（已去校验，处理分片/粘包）。"""
        self.buf.extend(chunk if isinstance(chunk, bytes) else chunk.encode("utf-8"))
        frames = []
        while True:
            idx = self.buf.find(b"\n")
            if idx < 0:
                break
            line = bytes(self.buf[:idx])
            del self.buf[:idx + 1]
            self.lines += 1
            text = line.decode("utf-8", "ignore").rstrip("\r")
            frame = self._validate(text)
            if frame is not None:
                frames.append(frame)
        return frames

    def _validate(self, line):
        if not line:
            return None
        if self.enable_checksum:
            if "*" not in line:
                self.dropped += 1
                return None
            body, ck = line.rsplit("*", 1)
            if not body or len(ck) != 2:
                self.dropped += 1
                return None
            if LoRaCodec.checksum(body.encode("utf-8")) != ck.upper():
                self.dropped += 1
                return None
            return body
        return line.rstrip("*").strip()


# ---------------------------------------------------------------------------
# 静态完整树模板（无数据时灰显完整树；运行时从 hexapod_bt 生成，失败回退）
# ---------------------------------------------------------------------------
FALLBACK_TEMPLATES_JSON = (
    "{\"主链\":{\"tree_name\":\"主链\",\"nodes\":[{\"name\":\"任务失败回退\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":0,\"is_leaf\":false},{\"name\":\"主流程_带安全监视\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"紧急打断监护_每tick\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"传感器恢复超时\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":false},{\"name\":\"IsSensorDataOk\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":3,\"is_leaf\":true},{\"name\":\"任务暂停监护_可恢复\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":false},{\"name\":\"任务阶段序列\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":3,\"is_leaf\":false},{\"name\":\"WaitTaskCommand\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":4,\"is_leaf\":true},{\"name\":\"SafetyInit 安全初始化\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":4,\"is_leaf\":false},{\"name\":\"传感器上线超时\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":5,\"is_leaf\":false},{\"name\":\"WaitSensorsReady\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"执行 回到初始姿态(含复位)\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":5,\"is_leaf\":true},{\"name\":\"DeployAndLand 下放落地\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":4,\"is_leaf\":false},{\"name\":\"下放等待超时\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":5,\"is_leaf\":false},{\"name\":\"WaitDeployment\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"落地超时\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":5,\"is_leaf\":false},{\"name\":\"IsLandingConfirmed\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"释放或回收分流\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":4,\"is_leaf\":false},{\"name\":\"释放分支_释放小蓝\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":5,\"is_leaf\":false},{\"name\":\"IsReleaseMission\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"执行 释放小蓝 ⑪（夹爪open）\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"WaitWinchHoisted\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"WaitHomeCmd\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"执行 回到初始姿态(含复位)\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"回收分支_抓取回收\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":5,\"is_leaf\":false},{\"name\":\"IsRecoveryMission\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"定位导航_带RTK精度监视\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":false},{\"name\":\"RTK等待超时\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":7,\"is_leaf\":false},{\"name\":\"WaitRtkPrecise\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":8,\"is_leaf\":true},{\"name\":\"定位导航步骤\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":7,\"is_leaf\":false},{\"name\":\"执行 自转搜索小蓝 ㉖\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":8,\"is_leaf\":true},{\"name\":\"执行 接近导航到攀爬点 ㉗（RTK粗导航+tag精导航）\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":8,\"is_leaf\":true},{\"name\":\"执行 攀爬到小蓝上 ㉘\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"执行 对接夹紧 ㉙㉚（tag导引+抬腿+夹爪clamp+确认）\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"WaitWinchHoisted\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"WaitHomeCmd\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"执行 回到初始姿态(含复位)\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":6,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":4,\"is_leaf\":true},{\"name\":\"失败处理\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"保持HOLD_不再回正\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"ReportStatus\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true}]},\"遥控测试链\":{\"tree_name\":\"遥控测试链\",\"nodes\":[{\"name\":\"遥控器测试链\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":0,\"is_leaf\":false},{\"name\":\"测试模式_home\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"遥控选择home\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"执行 回到初始姿态(含复位)\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"测试模式_walk\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"遥控选择walk\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"执行 行走\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"测试模式_climb\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"遥控选择climb\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"执行 攀爬到小蓝上 ㉘\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"测试模式_dock\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"遥控选择dock\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"执行 对接夹紧 ㉙㉚（tag导引+抬腿+夹爪clamp+确认）\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"测试模式_spin_search\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"遥控选择spin_search\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"执行 自转搜索小蓝 ㉖\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"测试模式_release\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":false},{\"name\":\"遥控选择release\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"执行 释放小蓝 ⑪（夹爪open）\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":2,\"is_leaf\":true},{\"name\":\"空闲待命\",\"status\":\"INVALID\",\"feedback\":\"\",\"depth\":1,\"is_leaf\":true}]}}"

)


def load_tree_templates():
    """生成两棵树的静态完整模板 dict；hexapod_bt/py_trees 不可用时用内嵌副本。"""
    try:
        import hexapod_bt
        ctx = hexapod_bt.FakeBridge(script={"mission": "recover"})
        trees = [hexapod_bt.snapshot_tree(
                     hexapod_bt.build_hexapod_tree(ctx), tree_name="主链"),
                 hexapod_bt.snapshot_tree(
                     hexapod_bt.build_remote_test_tree(ctx), tree_name="遥控测试链")]
        return {t["tree_name"]: {"tree_name": t["tree_name"], "nodes": t["nodes"]}
                for t in trees}
    except Exception:  # noqa: BLE001 —— 离线/无 py_trees 环境兜底
        return json.loads(FALLBACK_TEMPLATES_JSON)


# ---------------------------------------------------------------------------
# 小工具：线程安全日志缓冲 / 行为树快照容器
# ---------------------------------------------------------------------------
class LogBuf:
    def __init__(self, maxlen=25, notify=None):
        self._deq = collections.deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._notify = notify or (lambda: None)

    def add(self, ok, msg, **extra):
        entry = {"t": time.time(), "ok": bool(ok), "msg": msg}
        entry.update(extra)
        with self._lock:
            self._deq.append(entry)
        self._notify()

    def list(self):
        with self._lock:
            return list(self._deq)


class BtState:
    """最新行为树快照（订阅回调写，HTTP 读，跨线程）。"""

    _WAITING = {"tree_name": "", "root_status": "", "mission_status": "",
                "active_phase": "", "active_feedback": "", "nodes": []}

    def __init__(self, notify=None):
        self._notify = notify or (lambda: None)
        self._lock = threading.Lock()
        self.snapshot = None
        self.stamp = 0.0

    def update(self, snapshot):
        with self._lock:
            self.snapshot = snapshot
            self.stamp = time.time()
        self._notify()

    def view(self):
        with self._lock:
            snap, stamp = self.snapshot, self.stamp
        stale = snap is not None and time.time() - stamp > BT_STALE_S
        if snap is None or stale:
            data = dict(self._WAITING)
            data.update({"received": stamp if snap else 0,
                         "waiting": True, "stale": stale})
            return data
        data = dict(snap)
        data["received"] = stamp
        data["waiting"] = False
        data["stale"] = False
        return data


# ---------------------------------------------------------------------------
# PTY 虚拟串口传输（模拟真实串口：lora_node 打开 slave 路径收发）
# ---------------------------------------------------------------------------
class PtyTransport:
    """pty 串口对：master 由本节点持有读写，slave 路径给真实 lora_node 打开。

    持有 slave fd 防止对端关闭时 master 读抛 EIO；创建后立即对线路置 raw
    （关回显/输出处理），字节流行为等同真实串口。
    """

    def __init__(self):
        self.master_fd, self.slave_fd = pty.openpty()
        tty.setraw(self.slave_fd)          # 关闭 ECHO/OPOST，防止帧被回显/改写
        self.path = os.ttyname(self.slave_fd)

    def read(self, timeout=0.1):
        """读 master（lora_node 写向串口的上行帧字节）；超时返回 b''。"""
        ready, _, _ = select.select([self.master_fd], [], [], timeout)
        if not ready:
            return b""
        return os.read(self.master_fd, 512)

    def write(self, data):
        view = memoryview(data)
        while view:
            n = os.write(self.master_fd, view)
            view = view[n:]

    def close(self):
        for fd in (self.master_fd, self.slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass


class FakeTransport:
    """离线假串口：写入记录 + 可注入上行字节（自检用）。"""

    def __init__(self):
        self.written = []
        self.to_read = bytearray()
        self.path = "/dev/fake_pty"

    def read(self, timeout=0.1):
        chunk = bytes(self.to_read)
        del self.to_read[:]
        return chunk

    def write(self, data):
        self.written.append(bytes(data))

    def close(self):
        pass


# ---------------------------------------------------------------------------
# LoRa 链路（PTY 虚拟串口 / 话题直发双模式）
# ---------------------------------------------------------------------------
class LoraLink:
    """地面站侧 LoRa 链路仿真。

    pty 模式：组帧写 master -> 真实 lora_node 从 slave 读串口校验解码 ->
    /lora/command -> 行为树；行为树 STA -> /lora/status -> lora_node 写串口
    -> master 读到并解码。topic 模式：直接发布 /lora/command（下行），
    上行 STA 由 /lora/status 话题订阅侧喂回 handle_body()。
    """

    def __init__(self, log=None, notify=None, transport_factory=None,
                 topic_publish=None, now=time.time):
        self._log = log or (lambda *a, **k: None)
        self._notify = notify or (lambda: None)
        self._tf = transport_factory          # 测试注入；None = 真实 PtyTransport
        self._topic_publish = topic_publish   # f(body) -> connected（topic 模式）
        self._now = now
        self._lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self.mode = "off"                     # off | pty | topic
        self.transport = None
        self._reader_stop = threading.Event()
        self._reader_thread = None
        self.codec = LoRaCodec()
        self.frames = collections.deque(maxlen=40)
        self.sta = collections.deque(maxlen=12)
        self.tx_count = 0
        self.rx_count = 0
        self.last_rx_t = 0.0
        self._node_proc = None

    # ---- 模式切换 ----
    def set_mode(self, mode):
        if mode not in ("off", "pty", "topic"):
            return False, "未知链路模式: {}".format(mode)
        with self._lock:
            if mode == self.mode:
                return True, "链路模式已是 {}".format(mode)
            self.mode = mode
        if mode == "pty":
            self._open_pty()
            with self._lock:
                path = self.transport.path if self.transport else ""
            self._log.add(True, "LoRa 链路切换为 PTY 虚拟串口（{}）".format(path))
            return True, "PTY 虚拟串口已开启: {}".format(path)
        self._close_pty()
        self._log.add(True, "LoRa 链路切换为{}".format(
            "话题直发（/lora/command）" if mode == "topic" else "关闭"))
        return True, "链路模式: {}".format(mode)

    def _open_pty(self):
        with self._lock:
            if self.transport is not None:
                return
            self.transport = (self._tf() if self._tf else PtyTransport())
            self._reader_stop.clear()
            self._reader_thread = threading.Thread(
                target=self._reader, daemon=True, name="lora-pty-reader")
            self._reader_thread.start()

    def _close_pty(self):
        """关闭 PTY：slave 路径即将失效，lora_node 子进程一并停止。"""
        with self._lock:
            transport = self.transport
            self.transport = None
        self._reader_stop.set()
        if transport is not None:
            transport.close()
        self._kill_lora_node()

    # ---- 串口读线程 ----
    def _reader(self):
        while not self._reader_stop.is_set():
            with self._lock:
                transport = self.transport
            if transport is None:
                return
            try:
                chunk = transport.read(0.1)
            except OSError:
                time.sleep(0.2)
                continue
            if not chunk:
                time.sleep(0.02)      # 假串口即刻返回空，避免忙轮询
                continue
            for body in self.codec.feed(chunk):
                self.handle_body(body, via="串口")

    # ---- 收发 ----
    def send_cmd(self, op, param="NOW"):
        if op not in LORA_OPS:
            return False, "未知 LoRa 命令: {}".format(op)
        body = "CMD,HEX,{},{}".format(op, param)
        with self._lock:
            mode = self.mode
            transport = self.transport
        frame = LoRaCodec.build_frame(body)
        ck = LoRaCodec.checksum(body.encode("utf-8"))
        if mode == "pty":
            if transport is None:
                return False, "PTY 未开启（远端控制台选择 PTY 模式）"
            with self._tx_lock:
                try:
                    transport.write(frame)
                except OSError as exc:
                    return False, "串口写入失败: {}".format(exc)
            with self._lock:
                self.tx_count += 1
                self.frames.append({"t": self._now(), "dir": "tx",
                                    "body": body, "ck": ck, "via": "串口"})
            self._notify()
            return True, "已发送 {}*{}（PTY 串口 -> lora_node）".format(body, ck)
        if mode == "topic":
            if self._topic_publish is None:
                return False, "话题直发不可用（无 ROS 发布器）"
            connected = self._topic_publish(body)
            with self._lock:
                self.tx_count += 1
                self.frames.append({"t": self._now(), "dir": "tx",
                                    "body": body, "ck": ck, "via": "话题"})
            self._notify()
            return True, "已发布 {} {}（话题直发）".format(
                LORA_COMMAND_TOPIC, body) + ("" if connected else "（无订阅者，运行器未启动？）")
        return False, "LoRa 链路未开启（远端控制台选择 PTY 或话题直发）"

    def handle_body(self, body, via="串口"):
        """处理一帧上行净帧（STA 回传）：记日志/解析/通知（串口与话题共用）。"""
        ck = LoRaCodec.checksum(body.encode("utf-8"))
        with self._lock:
            self.rx_count += 1
            self.last_rx_t = self._now()
            self.frames.append({"t": self._now(), "dir": "rx",
                                "body": body, "ck": ck, "via": via})
            fields = body.split(",")
            if len(fields) >= 3 and fields[0] == "STA":
                self.sta.append({"t": self._now(), "status": fields[2],
                                 "x": fields[3] if len(fields) > 3 else "",
                                 "y": fields[4] if len(fields) > 4 else ""})
        self._notify()

    # ---- lora_node 子进程（可选自动拉起） ----
    def spawn_lora_node(self, on):
        if not on:
            self._kill_lora_node()
            return True, "已停止 lora_node"
        with self._lock:
            mode, transport = self.mode, self.transport
        if mode != "pty" or transport is None:
            return False, "需先开启 PTY 虚拟串口再拉起 lora_node"
        if self._node_proc is not None and self._node_proc.poll() is None:
            return True, "lora_node 已在运行"
        script = _find_lora_script()
        if script is None:
            return False, "未找到 lora 包的 lora_node.py（workspace 未编译？）"
        self._node_proc = subprocess.Popen(
            [sys.executable, script, "_port:=" + transport.path],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self._log.add(True, "已拉起 lora_node（{} _port:={}）".format(
            script, transport.path))
        return True, "lora_node 已启动（串口 {}）".format(transport.path)

    def _kill_lora_node(self):
        proc = self._node_proc
        self._node_proc = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()

    def shutdown(self):
        self._close_pty()

    # ---- 视图 ----
    def view(self):
        with self._lock:
            node_on = (self._node_proc is not None
                       and self._node_proc.poll() is None)
            last_rx = self.last_rx_t
            return {
                "mode": self.mode,
                "pty_open": self.transport is not None,
                "slave_path": self.transport.path if self.transport else "",
                "lora_node_on": node_on,
                "tx": self.tx_count, "rx": self.rx_count,
                "dropped": self.codec.dropped,
                "last_rx_age_s": (self._now() - last_rx) if last_rx else None,
                "frames": list(self.frames)[-14:],
                "sta": list(self.sta),
            }


def _find_lora_script():
    try:
        import rospkg
        path = os.path.join(rospkg.RosPack().get_path("lora"),
                            "scripts", "lora_node.py")
        if os.path.isfile(path):
            return path
    except Exception:  # noqa: BLE001
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    for rel in ("../../reference/lora/scripts/lora_node.py",):
        cand = os.path.normpath(os.path.join(here, rel))
        if os.path.isfile(cand):
            return cand
    return None


# ---------------------------------------------------------------------------
# 模拟注入发布器（需求4：开关周期发布，通过状态自检）
# ---------------------------------------------------------------------------
class SimInjector:
    """模拟话题发布器：开关启用后周期发布；一次性按钮单帧发布。

    发布口径与 sim_manual.py 一致（健康帧六路全在线、编码器落地角 135、
    /fix 对角协方差 0.01）。publish 可注入（自检/离线），默认走 ROS。
    """

    TOGGLES = {
        "sensors": "传感器自检通过（sensor_health 2Hz 全在线 + 编码器帧）",
        "landed": "落地确认（开=landed true / 关=false，随编码器帧 2Hz）",
        "rtk": "RTK 精准（/fix 对角 0.01 1Hz）",
    }
    ONCES = ("sensors_ok", "landed", "not_landed", "rtk_good", "rtk_bad",
             "sensor_bad_imu", "sensor_bad_gps", "sensor_bad_rtk",
             "sensor_bad_servo", "sensor_bad_stereo", "sensor_bad_mono",
             "task_bogus")

    def __init__(self, publish=None, lora_send=None, log=None, notify=None,
                 now=time.time):
        self._publish = publish or self._ros_publish   # f(topic, msg) -> connected
        self._lora = lora_send                          # f(op) -> (ok,msg)
        self._log = log or LogBuf(notify=notify or (lambda: None))
        self._notify = notify or (lambda: None)
        self._now = now
        self._lock = threading.Lock()
        self._toggle = {"sensors": False, "landed": False, "rtk": False}
        self._encoder_landed = False   # 编码器帧携带的落地状态（最近一次设置）
        self._tick_count = 0

    # ---- 消息构造（ROS 类型延迟导入） ----
    @staticmethod
    def _health_arr(bad=None):
        from grasp_hexapod_msgs.msg import SensorHealth, SensorHealthArray
        arr = SensorHealthArray()
        for name in SENSOR_NAMES:
            h = SensorHealth()
            h.name, h.online = name, True
            if bad and name == bad:
                h.fresh, h.freq_hz, h.age_s = False, 0.0, 9.99
                h.reason = "看板注入异常"
            else:
                h.fresh, h.freq_hz, h.age_s = True, 50.0, 0.02
                h.reason = ""
            arr.sensors.append(h)
        return arr

    @staticmethod
    def _encoder(landed):
        from grasp_hexapod_msgs.msg import EncoderState
        m = EncoderState()
        m.landed = landed
        m.angle = 135.0 if landed else 45.0
        m.reason = "看板注入:已落地" if landed else "看板注入:未落地"
        return m

    @staticmethod
    def _fix(cov):
        from sensor_msgs.msg import NavSatFix
        m = NavSatFix()
        m.status.status = 0
        m.position_covariance = [cov, 0, 0, 0, cov, 0, 0, 0, cov]
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return m

    def _ros_publish(self, topic, msg):
        import rospy
        registry = getattr(self, "_pub_registry", None)
        if registry is None:
            registry = self._pub_registry = {}
        pub = registry.get(topic)
        if pub is None:
            pub = rospy.Publisher(topic, type(msg), queue_size=5)
            registry[topic] = pub
        deadline = time.time() + 0.6
        while pub.get_num_connections() == 0 and time.time() < deadline:
            time.sleep(0.05)
        pub.publish(msg)
        return pub.get_num_connections() > 0

    # ---- 周期发布循环（0.5s 一拍：传感器/编码器 2Hz，RTK 1Hz） ----
    # 注：IsSensorDataOk 的健康报告要求 sensor_health 与 encoder_state 同时
    # 有帧，故「传感器自检」开关一并发布编码器帧（落地状态=最近一次设置）。
    def tick(self):
        with self._lock:
            sensors = self._toggle["sensors"]
            landed_on = self._toggle["landed"]
            rtk = self._toggle["rtk"]
            encoder_landed = self._encoder_landed
            self._tick_count += 1
            rtk_due = self._tick_count % 2 == 0
        try:
            if sensors:
                self._publish(SENSOR_HEALTH_TOPIC, self._health_arr())
            if sensors or landed_on:
                self._publish(ENCODER_TOPIC, self._encoder(encoder_landed))
            if rtk and rtk_due:
                self._publish(FIX_TOPIC, self._fix(0.01))
        except Exception as exc:  # noqa: BLE001
            self._log.add(False, "周期发布失败: {}".format(exc))

    # ---- 接口 ----
    def toggle(self, key):
        if key not in self._toggle:
            return False, "未知开关: {}".format(key)
        with self._lock:
            self._toggle[key] = not self._toggle[key]
            on = self._toggle[key]
            if key == "landed":
                self._encoder_landed = on     # 开=已落地 / 关=未落地
        self._log.add(True, "{} 已{}".format(
            self.TOGGLES[key], "开启" if on else "关闭"))
        if on:
            self.tick()                       # 立即发一拍，不等下一周期
        return True, "{} {}".format(
            self.TOGGLES[key], "开启" if on else "关闭")

    def once(self, action):
        if action not in self.ONCES:
            return False, "未知模拟动作: {}".format(action)
        try:
            if action == "sensors_ok":
                c1 = self._publish(SENSOR_HEALTH_TOPIC, self._health_arr())
                with self._lock:
                    landed = self._encoder_landed
                c2 = self._publish(ENCODER_TOPIC, self._encoder(landed))
                connected = c1 and c2
                msg = "已发布六路全健康帧 + 编码器帧" + (
                    "" if connected else "（无订阅者）")
            elif action == "landed":
                with self._lock:
                    self._encoder_landed = True
                connected = self._publish(ENCODER_TOPIC, self._encoder(True))
                msg = "已发布确认落地（landed=true，一帧缓存生效；持续帧跟随此状态）" + (
                    "" if connected else "（无订阅者）")
            elif action == "not_landed":
                with self._lock:
                    self._encoder_landed = False
                connected = self._publish(ENCODER_TOPIC, self._encoder(False))
                msg = "已发布未落地（landed=false）" + (
                    "" if connected else "（无订阅者）")
            elif action == "rtk_good":
                connected = self._publish(FIX_TOPIC, self._fix(0.01))
                msg = "已发布 /fix 对角协方差 0.01（良好）" + (
                    "" if connected else "（无订阅者）")
            elif action == "rtk_bad":
                connected = self._publish(FIX_TOPIC, self._fix(9.0))
                msg = "已发布 /fix 对角协方差 9.0（超限，触发 RTK 停走）" + (
                    "" if connected else "（无订阅者）")
            elif action.startswith("sensor_bad_"):
                name = action[len("sensor_bad_"):]
                connected = self._publish(SENSOR_HEALTH_TOPIC,
                                          self._health_arr(bad=name))
                msg = "已注入 {} 不新鲜帧（停走保持；恢复点全健康帧）".format(name) + (
                    "" if connected else "（无订阅者）")
            elif action == "task_bogus":
                if self._lora is None:
                    return False, "LoRa 链路未配置（远端控制台有 BOGUS 按钮）"
                ok, msg = self._lora("BOGUS")
                self._log.add(ok, msg)
                return ok, msg
            else:
                return False, "未知模拟动作: {}".format(action)
        except Exception as exc:  # noqa: BLE001
            msg = "发布失败: {}".format(exc)
            self._log.add(False, msg)
            return False, msg
        self._log.add(True, msg)
        return True, msg

    def view(self):
        with self._lock:
            return {"toggles": dict(self._toggle), "log": self._log.list()}


# ---------------------------------------------------------------------------
# 模式控制（需求3：直接调 switch_mode / gripper_act，行为树/遥控模式下均可）
# ---------------------------------------------------------------------------
class ModeControl:
    def __init__(self, caller=None, log=None, notify=None):
        self._caller = caller or self._ros_call   # f(kind, value) -> (ok, msg)
        self._log = log or LogBuf(notify=notify or (lambda: None))
        self._notify = notify or (lambda: None)
        self._lock = threading.Lock()
        self.busy = False

    def request(self, kind, value):
        with self._lock:
            if self.busy:
                return False, "上一个模式请求仍在执行（服务阻塞式，稍候）"
            self.busy = True
        self._notify()

        def _run():
            try:
                ok, msg = self._caller(kind, value)
            except Exception as exc:  # noqa: BLE001
                ok, msg = False, "调用异常: {}".format(exc)
            with self._lock:
                self.busy = False
            self._log.add(ok, "{}({}) → {}".format(
                "switch_mode" if kind == "mode" else "gripper_act",
                value, msg))
        threading.Thread(target=_run, daemon=True).start()
        return True, "已提交 {}({})（服务阻塞式，结果见日志）".format(
            "switch_mode" if kind == "mode" else "gripper_act", value)

    @staticmethod
    def _ros_call(kind, value):
        import rospy
        if kind == "mode":
            from grasp_hexapod_msgs.srv import SwitchMode
            service, srv, field = SWITCH_MODE_SERVICE, SwitchMode, "target_mode"
        else:
            from grasp_hexapod_msgs.srv import GripperAct
            service, srv, field = GRIPPER_SERVICE, GripperAct, "action"
        try:
            rospy.wait_for_service(service, timeout=5.0)
        except Exception:  # noqa: BLE001
            return False, "服务不可用: {}（先启动模式执行端或 sim 托管）".format(service)
        proxy = rospy.ServiceProxy(service, srv)
        resp = proxy(**{field: value})
        return bool(resp.success), resp.message or ""

    def view(self):
        with self._lock:
            busy = self.busy
        return {"busy": busy, "log": self._log.list()}


# ---------------------------------------------------------------------------
# 自动放行状态机（需求5：反馈后 2s 自动发送当前步骤的通过命令）
# ---------------------------------------------------------------------------
class AutoPilot:
    """自动/手动放行核。

    反馈源：active_phase 变化（bt_state）与 STA 帧到达（串口/话题）。
    自动模式：反馈 -> 2s 倒计时 -> 按 resolve_pass 放行当前步骤
    （lora 走链路、sim 走模拟话题）；每个「阶段进入」只自动发一次
    （阶段离开再进入视为新回合）。tick() 由后台线程 10Hz 驱动。
    """

    def __init__(self, executor, log=None, notify=None, now=time.time,
                 delay_s=AUTO_DELAY_S):
        self._exec = executor                  # f(channel, value) -> (ok, msg)
        self._log = log or LogBuf(notify=notify or (lambda: None))
        self._notify = notify or (lambda: None)
        self._now = now
        self.delay_s = delay_s
        self._lock = threading.Lock()
        self.auto_on = False
        self.phase = ""
        self._episode = 0
        self._fired = collections.deque(maxlen=8)   # (episode, channel, value)
        self.pending = None

    # ---- 反馈入口 ----
    def on_phase(self, phase):
        with self._lock:
            changed = phase != self.phase
            if changed:
                self._episode += 1
                self.phase = phase
                self.pending = None
        if changed:
            self._feedback("阶段变化")

    def on_sta(self):
        self._feedback("STA 回传")

    def set_auto(self, on):
        with self._lock:
            self.auto_on = bool(on)
            self.pending = None
        self._log.add(True, "自动放行已{}".format("开启" if on else "关闭"))
        if on:
            self._feedback("自动开启")
        return True, "自动放行 {}".format("开启" if on else "关闭")

    def _feedback(self, src):
        with self._lock:
            if not self.auto_on:
                return
            episode, phase = self._episode, self.phase
        channel, value, label = resolve_pass(phase)
        if channel is None:
            with self._lock:
                if self.phase == phase:
                    self.pending = None
            return
        with self._lock:
            if (episode, channel, value) in self._fired:
                return
            self.pending = {
                "episode": episode, "phase": phase,
                "channel": channel, "value": value, "label": label,
                "fire_at": self._now() + self.delay_s,
            }
        self._log.add(True, "反馈到达（{}），{:.0f}s 后自动{}（{}）".format(
            src, self.delay_s, label,
            "LoRa 串口" if channel == "lora" else "模拟话题"))

    # ---- 10Hz tick：到点执行 / 阶段已变则取消 ----
    def tick(self):
        with self._lock:
            pending = self.pending
            if pending is None:
                return
            if not self.auto_on:
                self.pending = None
                return
            if self.phase != pending["phase"]:
                self.pending = None
                return
            if self._now() < pending["fire_at"]:
                return
            self._fired.append((pending["episode"], pending["channel"],
                                pending["value"]))
            self.pending = None
        try:
            ok, msg = self._exec(pending["channel"], pending["value"])
        except Exception as exc:  # noqa: BLE001
            ok, msg = False, "执行异常: {}".format(exc)
        self._log.add(ok, "自动放行: {}".format(msg))

    def view(self):
        with self._lock:
            pending = dict(self.pending) if self.pending else None
            return {"auto_on": self.auto_on, "pending": pending}


# ---------------------------------------------------------------------------
# 资源监测（整机 CPU/内存/温度/磁盘 + 看板进程自身；纯 /proc 与 /sys 读取）
# ---------------------------------------------------------------------------
class SysMonitor:
    """系统资源采样器：sample() 一拍，start() 后台线程按 interval 周期采。

    不引入 psutil 依赖（与看板离线自包含原则一致）：
      CPU   /proc/stat 累计节拍差分（首次拍无差分 -> None）
      内存  /proc/meminfo MemTotal / MemAvailable
      温度  /sys/class/thermal/thermal_zone*/ 取最热一路为头条，附前几路明细
      磁盘  os.statvfs("/") 根分区占用
      看板  /proc/self/stat utime+stime 差分 -> 进程 CPU%，VmRSS -> 进程内存
    单项读取失败记 None（页面显示 —），不影响看板其余功能；hist 保留最近
    HIST_LEN 拍 CPU/内存走势（约 1 分钟）供悬浮提示。每次采样经 notify()
    驱动 /sys.json 更新（独立端点，不打断 state.json 的版本缓存）。
    """

    HIST_LEN = 60

    def __init__(self, notify=None, interval=1.0):
        self._notify = notify or (lambda: None)
        self._interval = float(interval)
        self._lock = threading.Lock()
        self._data = {}
        self._hist = []                # [{"cpu":..,"mem":..}] 最近 HIST_LEN 拍
        self._cpu_tot = None           # /proc/stat 上一拍 (累计, idle+iowait)
        self._self_tot = None          # 上一拍 (utime+stime, 时刻)
        self._stop = threading.Event()
        self._thread = None
        self._clk = os.sysconf("SC_CLK_TCK")

    # ---- 单项采样（失败静默置 None） ----
    def _cpu_pct(self):
        try:
            with open("/proc/stat") as fh:
                vals = [int(v) for v in fh.readline().split()[1:]]
            total = float(sum(vals))
            idle = float(vals[3] + (vals[4] if len(vals) > 4 else 0))
        except (OSError, ValueError, IndexError):
            return None
        prev = self._cpu_tot
        self._cpu_tot = (total, idle)
        if prev is None:
            return None
        d_tot, d_idle = total - prev[0], idle - prev[1]
        if d_tot <= 0:
            return None
        return max(0.0, min(100.0, (d_tot - d_idle) / d_tot * 100.0))

    def _self_stats(self):
        out = {"self_cpu": None, "self_rss_mb": None}
        try:
            # comm 可含空格，剥掉 "(...)" 段后 utime/stime 位于偏移 11/12
            with open("/proc/self/stat") as fh:
                fields = fh.read().rsplit(")", 1)[1].split()
            ticks = float(fields[11]) + float(fields[12])
            with open("/proc/self/status") as fh:
                rss_kb = next((float(line.split()[1]) for line in fh
                               if line.startswith("VmRSS:")), None)
            now = time.time()
            prev = self._self_tot
            self._self_tot = (ticks, now)
            if prev is not None and now > prev[1] and self._clk > 0:
                out["self_cpu"] = max(0.0, (ticks - prev[0])
                                      / ((now - prev[1]) * self._clk) * 100.0)
            if rss_kb is not None:
                out["self_rss_mb"] = rss_kb / 1024.0
        except (OSError, ValueError, IndexError):
            pass
        return out

    # ---- 一拍完整采样 ----
    def sample(self):
        data = {"cpu": self._cpu_pct(), "load1": None,
                "mem_pct": None, "mem_used_gb": None, "mem_total_gb": None,
                "temp_max": None, "temps": [],
                "disk_pct": None, "disk_used_gb": None, "disk_total_gb": None}
        try:
            with open("/proc/loadavg") as fh:
                data["load1"] = float(fh.read().split()[0])
        except (OSError, ValueError, IndexError):
            pass
        try:
            info = {}
            with open("/proc/meminfo") as fh:
                for line in fh:
                    key, rest = line.split(":", 1)
                    info[key] = float(rest.split()[0])          # kB
            total, avail = info.get("MemTotal", 0.0), \
                info.get("MemAvailable", info.get("MemFree", 0.0))
            if total > 0:
                used = total - avail
                data["mem_total_gb"] = total / 1048576.0        # kB -> GB
                data["mem_used_gb"] = used / 1048576.0
                data["mem_pct"] = used / total * 100.0
        except (OSError, ValueError, IndexError):
            pass
        try:
            zones = []
            base = "/sys/class/thermal"
            for name in os.listdir(base):
                if not name.startswith("thermal_zone"):
                    continue
                try:
                    with open(os.path.join(base, name, "type")) as fh:
                        ztype = fh.read().strip()
                    with open(os.path.join(base, name, "temp")) as fh:
                        ztemp = int(fh.read().strip()) / 1000.0
                except (OSError, ValueError):
                    continue
                if ztemp > 0:
                    zones.append({"zone": ztype, "temp": ztemp})
            zones.sort(key=lambda z: -z["temp"])
            if zones:
                data["temps"] = zones[:4]
                data["temp_max"] = zones[0]["temp"]
        except OSError:
            pass
        try:
            st = os.statvfs("/")
            total = st.f_blocks * st.f_frsize
            used = (st.f_blocks - st.f_bavail) * st.f_frsize
            if total > 0:
                data["disk_total_gb"] = total / 1073741824.0    # B -> GB
                data["disk_used_gb"] = used / 1073741824.0
                data["disk_pct"] = used / total * 100.0
        except OSError:
            pass
        data.update(self._self_stats())
        with self._lock:
            self._data = data
            if data["cpu"] is not None or data["mem_pct"] is not None:
                self._hist.append({"cpu": data["cpu"],
                                   "mem": data["mem_pct"]})
                del self._hist[:-self.HIST_LEN]
        self._notify()

    # ---- 后台线程 ----
    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self.sample()                  # 先出一拍（CPU 差分下一拍补上）
        self._thread = threading.Thread(target=self._loop, daemon=True,
                                        name="sys-monitor")
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _loop(self):
        while not self._stop.wait(self._interval):
            try:
                self.sample()
            except Exception:  # noqa: BLE001 —— 监测异常不影响看板主功能
                pass

    def view(self):
        with self._lock:
            data = dict(self._data)
            data["hist"] = list(self._hist)
            return data


# ---------------------------------------------------------------------------
# 核心聚合（state.json 装配 + 版本号载荷缓存）
# ---------------------------------------------------------------------------
class DashboardCore:
    def __init__(self):
        self._ver = 0
        self._payload = None
        self._key = None
        self.bt = BtState(notify=self.bump)
        self.remote_cmd = {"mode": "", "t": 0.0}
        self.lora_log = LogBuf(notify=self.bump)
        self.lora = LoraLink(log=self.lora_log, notify=self.bump)
        self.sim_log = LogBuf(notify=self.bump)
        self.sim = SimInjector(log=self.sim_log, notify=self.bump)
        self.mode_log = LogBuf(notify=self.bump)
        self.modes = ModeControl(log=self.mode_log, notify=self.bump)
        self.auto_log = LogBuf(notify=self.bump)
        self.auto = AutoPilot(executor=self._auto_exec, log=self.auto_log,
                              notify=self.bump)
        self.sim_modes = SimModeService(
            log=self.mode_log, notify=self.bump)
        self.sysmon = SysMonitor(notify=self.bump)

    def bump(self):
        self._ver += 1

    def _auto_exec(self, channel, value):
        if channel == "lora":
            return self.lora.send_cmd(value)
        if channel == "sim":
            return self.sim.once(value)
        return False, "未知放行通道: {}".format(channel)

    def on_remote_cmd(self, mode):
        self.remote_cmd = {"mode": mode, "t": time.time()}
        self.bump()

    def payload(self):
        bt_view = self.bt.view()
        key = (self._ver, id(self.bt.snapshot), bt_view["stale"],
               bt_view["waiting"])
        if key == self._key:
            return self._payload
        remote = self.auto.view()
        phase = bt_view["active_phase"]
        remote.update({
            "suggest": None if remote["auto_on"] else suggest_for_phase(phase),
            "phase": phase,
            "mission": bt_view["mission_status"],
            "root": bt_view["root_status"],
            "log": self.auto_log.list(),
        })
        data = {
            "server_now": time.time(),
            "bt": bt_view,
            "sim": self.sim.view(),
            "mode": dict(self.modes.view(),
                         sim_service=self.sim_modes.view()),
            "lora": self.lora.view(),
            "remote": remote,
            "remote_cmd": ({"mode": self.remote_cmd["mode"],
                            "age_s": time.time() - self.remote_cmd["t"]}
                           if self.remote_cmd["mode"] else None),
        }
        self._payload = json.dumps(data, ensure_ascii=False)
        self._key = key
        return self._payload


# ---------------------------------------------------------------------------
# 虚拟手柄 -> /joy（沿用 v1：POST /joy 每帧即时发布 + 停报 watchdog 松手）
# ---------------------------------------------------------------------------
JOY_AXES_LEN = 8
JOY_BUTTONS_LEN = 11


def _parse_joy_body(body):
    if not isinstance(body, dict):
        return None, None, "载荷不是 JSON 对象"
    axes, buttons = body.get("axes"), body.get("buttons")
    if not isinstance(axes, list) or not isinstance(buttons, list):
        return None, None, "axes/buttons 必须是数组"
    if len(axes) > 16 or len(buttons) > 32:
        return None, None, "axes/buttons 超长"
    try:
        axes = [max(-1.0, min(1.0, float(a))) for a in axes]
        buttons = [1 if b else 0 for b in buttons]
    except (TypeError, ValueError):
        return None, None, "axes/buttons 含非数值"
    return axes, buttons, ""


class JoyLink:
    def __init__(self, pub, log=None, now_fn=time.time, make_msg=None):
        self._pub = pub
        self._log = log
        self._now = now_fn
        self._make_msg = make_msg or self._default_msg
        self._lock = threading.Lock()
        self._last_rx = 0.0
        self._active = False

    @staticmethod
    def _default_msg(axes, buttons):
        import rospy
        from sensor_msgs.msg import Joy
        msg = Joy()
        msg.header.stamp = rospy.Time.now()
        msg.axes = axes
        msg.buttons = buttons
        return msg

    def _publish_joy(self, axes, buttons):
        self._pub.publish(self._make_msg(axes, buttons))

    def update(self, axes, buttons):
        try:
            self._publish_joy(axes, buttons)
        except Exception as exc:  # noqa: BLE001
            return False, "发布失败: {}".format(exc)
        with self._lock:
            self._last_rx = self._now()
            self._active = True
        return True, "已发布 /joy axes={} buttons={}".format(
            len(axes), len(buttons))

    def watchdog(self):
        with self._lock:
            stale = self._active and self._now() - self._last_rx > JOY_STALE_S
        if not stale:
            return
        try:
            self._publish_joy([0.0] * JOY_AXES_LEN, [0] * JOY_BUTTONS_LEN)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._active = False
        if self._log:
            self._log("虚拟手柄停止上报，已补发全零帧（摇杆回中+按键松开）")

    def view(self):
        with self._lock:
            now = self._now()
            active = self._active and now - self._last_rx <= JOY_STALE_S
            age = (now - self._last_rx) if self._last_rx else None
        try:
            subs = int(self._pub.get_num_connections())
        except AttributeError:
            subs = 0
        return {"active": active, "age_s": age, "subscribers": subs}


# ---------------------------------------------------------------------------
# 页面（自包含 HTML/CSS/JS；模板 JSON 注入占位符）
# ---------------------------------------------------------------------------
_PAGE_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
<title>Hexapod 行为树 · 实时看板</title>
<style>
  :root {
    color-scheme: light;
    --bg:#f3f6fa; --surface:#ffffff; --surface-soft:#f8fafc;
    --ink:#172033; --muted:#5f6f82; --line:#dfe6ee;
    --primary:#1d4ed8; --primary-soft:#eff6ff;
    --running:#2563eb; --success:#16a34a; --warning:#d97706; --danger:#dc2626;
    --current:#0891b2; --radius-lg:16px; --radius-md:12px; --radius-sm:8px;
    --shadow:0 8px 24px rgba(15,23,42,.06);
    --font:-apple-system,BlinkMacSystemFont,"Segoe UI","Noto Sans CJK SC",
           "WenQuanYi Micro Hei","Microsoft YaHei",sans-serif;
    --mono:"SFMono-Regular",Consolas,"Liberation Mono",monospace;
  }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--ink);
         font:14px/1.55 var(--font); }
  button,input { font:inherit; }
  :where(button,input,summary,[tabindex]):focus-visible {
    outline:3px solid rgba(37,99,235,.32); outline-offset:2px;
  }
  header { position:sticky; top:0; z-index:20; padding:12px 22px;
           background:rgba(255,255,255,.96); border-bottom:1px solid var(--line);
           display:flex; flex-wrap:wrap; gap:8px; align-items:center;
           backdrop-filter:blur(12px); }
  header .title { margin-right:auto; font-size:17px; font-weight:800; letter-spacing:.2px; }
  header .title::before { content:""; display:inline-block; width:10px; height:10px;
                          margin-right:9px; border-radius:3px; background:var(--primary);
                          box-shadow:0 0 0 4px var(--primary-soft); vertical-align:1px; }
  .chip { display:inline-flex; align-items:center; padding:4px 10px; border-radius:999px;
          background:var(--surface-soft); border:1px solid var(--line);
          font-size:12px; font-weight:650; white-space:nowrap; }
  .chip small { font-weight:500; color:var(--muted); }
  .simBadge { display:none; background:#fff7ed; border-color:#fed7aa; color:#9a3412; }
  .simBadge.on { display:inline-flex; }
  .st { display:inline-block; width:8px; height:8px; border-radius:50%;
        margin-right:6px; vertical-align:middle; flex:none; }
  .legend .cur-sw { width:11px; height:11px; border-radius:4px;
                    background:#ecfeff; border:2px solid #0891b2; }
  #staleBar { display:none; padding:8px 22px; background:#fff7ed; color:#9a3412;
              border-bottom:1px solid #fed7aa; font-size:13px; }

  #tabs { display:flex; gap:6px; padding:8px 22px; background:var(--surface);
          border-bottom:1px solid var(--line); overflow-x:auto; }
  #tabs button { padding:8px 16px; border:1px solid transparent; border-radius:10px;
                 background:transparent; color:var(--muted); font-weight:700;
                 cursor:pointer; white-space:nowrap; }
  #tabs button:hover { background:var(--surface-soft); color:var(--ink); }
  #tabs button.act { background:var(--primary-soft); border-color:#bfdbfe; color:var(--primary); }
  .view { width:100%; max-width:1800px; margin:0 auto; padding:18px 22px 64px; }

  /* ---- 行为树页 ---- */
  #viewBt .legend { display:flex; gap:8px 18px; flex-wrap:wrap; margin:0 0 12px;
                    color:var(--muted); font-size:12px; }
  #viewBt .legend > span { display:inline-flex; align-items:center; }
  .treeCard { padding:18px; }
  #phaseBox { padding:16px 18px; margin-bottom:14px; border:1px solid #dbeafe;
              border-radius:var(--radius-md);
              background:linear-gradient(135deg,#eff6ff,#ffffff 72%); }
  #phaseBox .label { color:var(--primary); font-size:12px; font-weight:750;
                     letter-spacing:.08em; text-transform:uppercase; }
  #phaseName { margin:3px 0 2px; font-size:24px; line-height:1.25; font-weight:800;
               letter-spacing:-.4px; overflow-wrap:anywhere; }
  #phaseFb { min-height:20px; color:var(--muted); font-size:13px; }
  #treeSel { display:flex; flex-wrap:wrap; gap:8px; margin:0 0 10px; align-items:center; }
  #treeSel > span { color:var(--muted); font-size:12px; font-weight:650; }
  #treeSel button { padding:5px 12px; border-radius:999px; cursor:pointer;
                    background:var(--surface); color:var(--muted);
                    border:1px solid var(--line); font-size:12px; font-weight:650; }
  #treeSel button:hover { border-color:#93c5fd; color:var(--primary); }
  #treeSel button.act { background:var(--primary); border-color:var(--primary); color:#ffffff; }
  #waiting { display:none; padding:22px; margin-bottom:10px; text-align:center;
             color:var(--muted); border:1px dashed #cbd5e1; border-radius:var(--radius-md);
             background:var(--surface-soft); }
  #treeWrap { padding:4px 2px 2px; overflow:auto; }
  ul.tree, ul.tree ul { list-style:none; margin:0; padding:0 0 0 22px; position:relative; }
  ul.tree { padding-left:4px; }
  ul.tree li { position:relative; padding:3px 0 3px 17px; }
  ul.tree li::before { content:""; position:absolute; left:0; top:0; bottom:0;
                       width:1px; background:var(--line); }
  ul.tree li::after { content:""; position:absolute; left:0; top:18px;
                      width:13px; height:1px; background:var(--line); }
  ul.tree li:last-child::before { bottom:auto; height:18px; }
  .node { display:inline-block; max-width:760px; padding:7px 11px 8px 9px;
          border-radius:10px; border:1px solid var(--line); border-left:3px solid #94a3b8;
          background:var(--surface); box-shadow:0 1px 2px rgba(15,23,42,.03); }
  .node .nm { font-weight:700; }
  .node .fb { margin-top:2px; color:var(--muted); font-size:12px; white-space:normal; }
  .node .dot { display:inline-block; width:9px; height:9px; border-radius:50%;
               margin-right:7px; vertical-align:middle; }
  .node .dot.pulse { animation:pulse 1.6s ease-in-out infinite; }
  @keyframes pulse { 0%,100% { opacity:1; } 50% { opacity:.35; } }
  @media (prefers-reduced-motion:reduce) {
    .node .dot.pulse, button.cmd.ready { animation:none; }
  }
  .node.r-running { border-color:#bfdbfe; border-left-color:var(--running);
                    background:#eff6ff; }
  .node.r-success { border-color:#bbf7d0; border-left-color:var(--success);
                    background:#f0fdf4; }
  .node.r-failure { border-color:#fecaca; border-left-color:var(--danger);
                    background:#fef2f2; }
  .node.r-invalid { border-left-color:#94a3b8; background:var(--surface-soft); opacity:.62; }
  .node.onpath { box-shadow:0 0 0 1px rgba(37,99,235,.12); }
  .node.dimmed { opacity:.42; }
  .node.cur { border-color:var(--current); border-left-color:var(--current);
              box-shadow:0 0 0 3px rgba(8,145,178,.16); background:#ecfeff; opacity:1; }
  .node .curtag { display:none; margin-left:8px; padding:1px 7px; border-radius:999px;
                  font-size:11px; font-weight:700; background:var(--current); color:#ffffff; }
  .node.cur .curtag { display:inline-block; }
  .branch-mark { margin-right:4px; color:var(--muted); font-size:11px; }

  /* ---- 主控台布局：行为树主区 + 右侧单列控制栏 ---- */
  .mainLayout { display:grid; grid-template-columns:minmax(0,1fr) minmax(340px,380px);
                gap:18px; align-items:start; }
  #treeCol { min-width:0; }
  #sideCol { display:flex; flex-direction:column; gap:14px; min-width:0; }
  .sideInner { display:flex; flex-direction:column; gap:14px; min-width:0; }
  #sideA .modeGrid { grid-template-columns:repeat(2,minmax(0,1fr)); }
  #sideA .modeGrid button.mode:last-child:nth-child(odd) { grid-column:1 / -1; }

  /* ---- 通用按钮/卡片 ---- */
  .card { padding:16px; border:1px solid var(--line); border-radius:var(--radius-lg);
          background:var(--surface); box-shadow:var(--shadow); }
  .card h3 { display:flex; flex-wrap:wrap; gap:4px 8px; align-items:baseline;
             margin:0 0 10px; font-size:15px; color:var(--ink); }
  .card h3 small { color:var(--muted); font-weight:500; font-size:11px; }
  button.b { padding:7px 13px; border-radius:9px; cursor:pointer;
             background:var(--surface); color:var(--ink); border:1px solid var(--line);
             font-size:13px; font-weight:650; transition:border-color .15s,background .15s; }
  button.b:hover { border-color:#93c5fd; background:var(--primary-soft); }
  button.b:disabled { opacity:.45; cursor:not-allowed; }
  button.b.warn { border-color:#fecaca; color:var(--danger); background:#fff7f7; }
  button.b.warn:hover { border-color:#fca5a5; background:#fef2f2; }
  button.b.on { background:#166534; border-color:#22c55e; color:#ffffff; }
  .btnrow { display:flex; flex-wrap:wrap; gap:8px; }
  .note { margin:7px 0 0; color:var(--muted); font-size:12px; }
  .statusLine { margin:0 0 10px; font-size:13px; }
  .statusLine b { color:var(--ink); }
  #spawnCmd { color:var(--primary); font-family:var(--mono); }
  input[type="number"] { width:72px; padding:5px 7px; border:1px solid var(--line);
                          border-radius:8px; background:var(--surface); color:var(--ink); }
  label { color:var(--muted); font-size:12px; }
  label:has(input[type="checkbox"]) { display:inline-flex; gap:7px; align-items:center;
                                      padding:7px 9px; border:1px solid var(--line);
                                      border-radius:9px; background:var(--surface-soft);
                                      cursor:pointer; }
  .logbox { max-height:240px; overflow:auto; padding:10px 12px; border-radius:10px;
            background:var(--surface-soft); border:1px solid var(--line);
            font:12px/1.7 var(--mono); }
  .logbox > div + div { margin-top:3px; }
  .logbox .t { margin-right:7px; color:var(--muted); }
  .logbox .bad { color:var(--danger); }
  .logbox .ok { color:var(--success); }
  #eventLogFilters button.b.on { background:var(--primary); border-color:var(--primary); color:#ffffff; }
  #eventLog .lg-row { display:flex; gap:7px; align-items:baseline; }
  #eventLog .lg-t { flex:none; color:var(--muted); }
  #eventLog .lg-src { flex:none; padding:0 6px; border-radius:999px; font-size:10px;
                      font-weight:700; background:var(--primary-soft); color:var(--primary); }
  #eventLog .lg-src.lora { background:#fff7ed; color:#c2410c; }
  #eventLog .lg-src.auto { background:#f0fdf4; color:#15803d; }
  #eventLog .lg-src.sim { background:#f5f3ff; color:#7c3aed; }
  #eventLog .lg-ok { color:var(--success); }
  #eventLog .lg-bad { color:var(--danger); }
  #eventLog .lg-msg { flex:1; min-width:0; overflow-wrap:anywhere; }
  details.card { padding:0; overflow:hidden; }
  details.card > summary { display:flex; flex-wrap:wrap; gap:4px 8px; align-items:baseline;
                          padding:14px 16px; list-style:none; cursor:pointer;
                          font-size:14px; font-weight:750; user-select:none; }
  details.card > summary::-webkit-details-marker { display:none; }
  details.card > summary::after { content:"▾"; margin-left:auto; color:var(--muted);
                                  font-size:15px; transition:transform .15s; }
  details.card > summary:hover { background:var(--surface-soft); }
  details.card[open] > summary::after { transform:rotate(180deg); }
  details.card > summary small { color:var(--muted); font-size:11px; font-weight:500; }
  .detailsBody { padding:0 16px 16px; border-top:1px solid var(--line); }
  .detailsBody > :first-child { margin-top:14px; }

  /* ---- 模式控制 ---- */
  .modeGrid { display:grid; grid-template-columns:repeat(auto-fill,minmax(150px,1fr)); gap:9px; }
  button.mode { min-height:62px; padding:11px 9px; border-radius:11px; cursor:pointer;
                background:var(--surface); color:var(--ink); border:1px solid var(--line);
                font-weight:750; font-size:14px; transition:border-color .15s,background .15s; }
  button.mode small { display:block; margin-top:3px; color:var(--muted);
                      font:11px/1.4 var(--mono); }
  button.mode:hover { border-color:#93c5fd; background:var(--primary-soft); }
  button.mode:active { transform:translateY(1px); }
  button.mode:disabled { opacity:.42; cursor:not-allowed; }
  button.mode.busy { border-color:#fbbf24; background:#fffbeb; }

  /* ---- 模拟注入 ---- */
  .simrow { display:flex; align-items:center; gap:12px; padding:12px 0;
            border-bottom:1px dashed var(--line); }
  .simrow:last-child { border-bottom:none; }
  .simrow .desc { flex:1; min-width:0; }
  .simrow .desc b { font-size:13px; }
  .simrow .desc span { display:block; margin-top:2px; color:var(--muted); font-size:12px; }
  .sw { position:relative; flex:none; width:50px; height:28px; padding:0;
        border:1px solid #cbd5e1; border-radius:999px; background:#e2e8f0;
        cursor:pointer; transition:background .18s,border-color .18s; }
  .sw::after { content:""; position:absolute; top:3px; left:3px; width:20px; height:20px;
               border-radius:50%; background:#ffffff; box-shadow:0 1px 3px rgba(15,23,42,.22);
               transition:left .18s; }
  .sw.on { background:var(--success); border-color:var(--success); }
  .sw.on::after { left:25px; }

  /* ---- 远端控制台 ---- */
  .linkstat { display:flex; flex-wrap:wrap; gap:7px; margin:10px 0 0; }
  .pathline { padding:8px 10px; border:1px solid #fed7aa; border-radius:9px;
              background:#fff7ed; color:#9a3412; font:12px/1.5 var(--mono); word-break:break-all; }
  .rbtns { display:grid; grid-template-columns:repeat(2,minmax(0,1fr)); gap:9px; }
  button.cmd { min-height:58px; padding:10px; border-radius:11px; cursor:pointer;
               background:var(--surface); color:var(--ink); border:1px solid var(--line);
               font-weight:750; font-size:13px; text-align:center;
               transition:border-color .15s,background .15s; }
  button.cmd small { display:block; margin-top:2px; color:var(--muted);
                     font:10px/1.4 var(--mono); }
  button.cmd:hover { border-color:#93c5fd; background:var(--primary-soft); }
  button.cmd:disabled { opacity:.4; cursor:not-allowed; }
  button.cmd.ready { border-color:#f59e0b; background:#fffbeb;
                     box-shadow:0 0 0 3px rgba(245,158,11,.14); }
  button.cmd .abadge { display:none; margin-left:6px; padding:1px 6px; border-radius:999px;
                       font-size:10px; background:var(--primary); color:#ffffff; }
  button.cmd.armed .abadge { display:inline-block; }
  #autoBox { display:flex; gap:11px; align-items:center; flex-wrap:wrap;
             padding:11px 12px; margin-bottom:11px; border:1px solid var(--line);
             border-radius:11px; background:var(--surface-soft); }
  #autoText { flex:1; min-width:180px; color:var(--muted); font-size:12px; }
  #autoText b { color:var(--primary); }
  .staTable { width:100%; border-collapse:collapse; font-size:12px; }
  .staTable th,.staTable td { padding:6px 7px; text-align:left;
                              border-bottom:1px solid var(--line); }
  .staTable th { color:var(--muted); font-weight:600; background:var(--surface-soft); }
  .staTable tr:last-child td { border-bottom:none; }
  .flog { font-size:11px; }
  .flog .tx { color:var(--primary); }
  .flog .rx { color:var(--success); }
  .flog .t { color:var(--muted); }

  /* ---- 虚拟手柄页 ---- */
  body.joy { overflow:hidden; overscroll-behavior:none; display:flex; flex-direction:column;
             height:100vh; height:100dvh; }
  body.joy footer, body.joy #staleBar, body.joy header .chip { display:none !important; }
  #viewJoy { display:none; flex:1; min-height:0; flex-direction:column; gap:14px;
             width:100%; max-width:860px; margin:0 auto; padding:16px; }
  #joyStatus { display:flex; flex-wrap:wrap; gap:8px; align-items:center; }
  #joyBtns { display:flex; gap:14px; justify-content:center; flex-wrap:wrap; }
  #joyDpad { display:grid; grid-template-columns:repeat(3,62px);
             grid-template-rows:repeat(3,50px); gap:6px; justify-content:center; }
  button.dp,button.pad { border:1px solid var(--line); background:var(--surface);
                         color:var(--ink); cursor:pointer; touch-action:none;
                         user-select:none; -webkit-user-select:none;
                         -webkit-tap-highlight-color:transparent;
                         box-shadow:0 3px 10px rgba(15,23,42,.06); }
  button.dp { border-radius:12px; font-weight:750; font-size:16px; line-height:1.1; }
  button.dp small,button.pad small { display:block; color:var(--muted);
                                     font-weight:500; font-size:11px; }
  button.dp.on,button.pad.on { background:var(--success); border-color:var(--success); color:#ffffff; }
  button.dp.on small,button.pad.on small { color:#dcfce7; }
  button.dp[data-dpad=up] { grid-column:2; grid-row:1; }
  button.dp[data-dpad=left] { grid-column:1; grid-row:2; }
  button.dp[data-dpad=right] { grid-column:3; grid-row:2; }
  button.dp[data-dpad=down] { grid-column:2; grid-row:3; }
  button.pad { min-width:76px; min-height:76px; border-radius:50%;
               font-weight:800; font-size:19px; line-height:1.15; }
  #joySticks { flex:1; min-height:0; display:flex; align-items:stretch;
               justify-content:space-around; gap:18px; }
  .stickBox { display:flex; flex-direction:column; align-items:center;
              justify-content:flex-end; gap:9px; min-width:0; }
  .stick { position:relative; flex:0 1 auto; min-height:0;
           height:min(40vmin,270px); aspect-ratio:1/1; border-radius:50%;
           border:1px solid #cbd5e1; background:radial-gradient(circle,#ffffff,#eef2f7);
           box-shadow:inset 0 2px 8px rgba(15,23,42,.06),0 8px 20px rgba(15,23,42,.08);
           touch-action:none; user-select:none; -webkit-user-select:none;
           -webkit-tap-highlight-color:transparent; }
  .stick::before { content:""; position:absolute; inset:0; margin:auto; width:70%; height:70%;
                   border:1px dashed #cbd5e1; border-radius:50%; }
  .knob { position:absolute; left:50%; top:50%; width:44%; height:44%;
          margin:-22% 0 0 -22%; border:1px solid #94a3b8; border-radius:50%;
          background:linear-gradient(145deg,#ffffff,#e2e8f0);
          box-shadow:0 5px 14px rgba(15,23,42,.18); pointer-events:none;
          transition:transform .08s; }
  .stick.live .knob { background:linear-gradient(145deg,#60a5fa,#2563eb);
                      border-color:#1d4ed8; transition:none; }
  .stickLabel { color:var(--muted); font-size:12px; white-space:nowrap; }
  .stickLabel span { color:var(--ink); font-family:var(--mono); }
  #joyHint { color:var(--muted); font-size:12px; text-align:center; }

  #toast { position:fixed; top:76px; right:20px; z-index:40; max-width:min(60vw,420px);
           padding:10px 15px; border:1px solid #86efac; border-radius:11px;
           background:#f0fdf4; color:#166534; font-size:13px; font-weight:650;
           opacity:0; transform:translateY(-6px); transition:opacity .2s,transform .2s;
           pointer-events:none; box-shadow:var(--shadow); }
  #toast.show { opacity:1; transform:translateY(0); }
  #toast.bad { border-color:#fca5a5; background:#fef2f2; color:#b91c1c; }
  footer { position:fixed; right:14px; bottom:0; padding:2px 6px; color:var(--muted);
           background:rgba(243,246,250,.92); font-size:11px; }

  /* ---- 相机 MJPEG ---- */
  #camImg { display:block; width:100%; aspect-ratio:848/480; border-radius:11px;
            background:#0f172a; object-fit:contain; }
  #camWrap { position:relative; overflow:hidden; border-radius:11px; background:#0f172a; }
  #camOff { position:absolute; inset:0; display:flex; flex-direction:column; gap:4px;
            align-items:center; justify-content:center; text-align:center;
            color:#cbd5e1; font-size:13px; font-weight:650; pointer-events:none; }
  #camOff small { color:#94a3b8; font-weight:500; font-size:11px; }
  #camWrap.live #camOff { display:none; }
  #camImg:not([src]) { visibility:hidden; }
  .camgrp { margin-left:4px; color:var(--muted); font-size:12px; font-weight:650; }
  .camgrp:first-child { margin-left:0; }
  #camCtrl button.b { padding:5px 10px; }
  #camCtrl button.b.on { background:var(--primary); border-color:var(--primary); color:#ffffff; }
  #camZoom { position:absolute; top:9px; right:9px; width:38px; height:38px;
             border:1px solid rgba(255,255,255,.35); border-radius:10px; cursor:pointer;
             background:rgba(15,23,42,.55); color:#ffffff; font-size:20px; line-height:1; }
  #camZoom:hover { background:rgba(15,23,42,.78); }
  #camOverlay { position:fixed; inset:0; z-index:60; display:none; flex-direction:column;
                align-items:center; justify-content:center; gap:12px;
                background:rgba(15,23,42,.94); }
  #camOverlay.show { display:flex; }
  #camOverlay img { max-width:96vw; max-height:90vh; width:auto; height:auto;
                    border-radius:10px; background:#0f172a; object-fit:contain; }
  #camShrink { padding:8px 16px; border:1px solid rgba(255,255,255,.35); border-radius:10px;
               cursor:pointer; background:rgba(15,23,42,.55); color:#ffffff; }

  @media (max-width:1320px) {
    .mainLayout { grid-template-columns:minmax(0,1fr) 350px; }
  }
  @media (max-width:1120px) {
    .mainLayout { grid-template-columns:minmax(0,1fr); }
    #sideCol { display:grid; grid-template-columns:repeat(2,minmax(0,1fr)); align-items:start; }
  }
  @media (max-width:760px) {
    header { position:static; padding:11px 13px; }
    header .title { width:100%; margin-bottom:3px; font-size:16px; }
    header #chipCpu, header #chipMem, header #chipTemp,
    header #chipDisk, header #chipSelf { display:none; }
    #tabs { padding:7px 13px; }
    .view { padding:13px 13px 56px; }
    #sideCol { grid-template-columns:minmax(0,1fr); }
    ul.tree ul { padding-left:10px; }
    ul.tree li { padding-left:10px; }
    ul.tree li::after { width:8px; }
    .treeCard { padding:13px; }
    .node { max-width:100%; padding:6px 8px; font-size:12px; }
    .node .nm, .node .fb { overflow-wrap:anywhere; }
    #phaseBox { padding:13px 14px; }
    #phaseName { font-size:20px; }
    .node { max-width:100%; }
    .rbtns { grid-template-columns:repeat(2,minmax(0,1fr)); }
    #toast { top:12px; right:12px; }
  }
  @media (max-width:430px) {
    #sideA .modeGrid { grid-template-columns:minmax(0,1fr); }
    #sideA .modeGrid button.mode:last-child:nth-child(odd) { grid-column:auto; }
    #joyBtns { gap:9px; }
    button.pad { min-width:66px; min-height:66px; }
    #joyDpad { grid-template-columns:repeat(3,54px); grid-template-rows:repeat(3,46px); }
  }
  @media (max-height:500px) and (orientation:landscape) {
    body.joy header { padding:6px 14px; }
    body.joy #tabs { padding:4px 14px; }
    body.joy #tabs button { padding:5px 12px; font-size:12px; }
    body.joy #viewJoy { display:grid !important;
                       grid-template-columns:190px minmax(0,1fr);
                       grid-template-rows:auto auto 1fr auto;
                       gap:7px 18px; padding:8px 16px; }
    #joyStatus { grid-column:1 / -1; grid-row:1; }
    #joyBtns { grid-column:1; grid-row:2; gap:8px; }
    #joyDpad { grid-column:1; grid-row:3; align-self:end;
               grid-template-columns:repeat(3,48px);
               grid-template-rows:repeat(3,40px); gap:5px; }
    #joySticks { grid-column:2; grid-row:2 / 4; }
    #joyHint { grid-column:1 / -1; grid-row:4; font-size:10px; line-height:1.35; }
    button.pad { min-width:58px; min-height:58px; font-size:16px; }
    .stick { height:min(34vh,180px); }
  }
</style>
</head>
<body>
<header>
  <span class="title">Hexapod 行为树 · 实时看板</span>
  <span id="chipRoot" class="chip">树状态 —</span>
  <span id="chipMission" class="chip">任务结果 —</span>
  <span id="chipLink" class="chip"><small>LoRa —</small></span>
  <span id="chipTime" class="chip"><small>—</small></span>
  <span id="chipCpu" class="chip"><small>CPU —</small></span>
  <span id="chipMem" class="chip"><small>内存 —</small></span>
  <span id="chipTemp" class="chip"><small>—°C</small></span>
  <span id="chipDisk" class="chip"><small>磁盘 —</small></span>
  <span id="chipSelf" class="chip"><small>看板 —</small></span>
  <span id="simBadge" class="chip simBadge">仿真中</span>
</header>
<nav id="tabs" role="tablist" aria-label="看板视图">
  <button id="tabBt" class="act" role="tab" aria-selected="true" aria-controls="viewBt">主控台</button>
  <button id="tabJoy" role="tab" aria-selected="false" aria-controls="viewJoy">虚拟手柄</button>
</nav>
<div id="staleBar">⚠ 行为树数据超过 5 秒未更新（bt_state 停止？运行器是否在运行）——树转灰显</div>

<div id="viewBt" class="view" role="tabpanel" aria-labelledby="tabBt">
  <div class="legend" aria-label="行为树状态图例">
    <span><span class="st" style="background:#2563eb"></span>RUNNING 执行中</span>
    <span><span class="st" style="background:#16a34a"></span>SUCCESS 已通过</span>
    <span><span class="st" style="background:#dc2626"></span>FAILURE 未通过</span>
    <span><span class="st cur-sw"></span>当前节点</span>
    <span><span class="st" style="background:#94a3b8"></span>INVALID 未访问</span>
  </div>
  <div class="mainLayout">
    <div id="treeCol">
      <section class="card treeCard" id="treeCard" aria-label="行为树运行状态">
        <div id="phaseBox">
          <div class="label">当前运行阶段</div>
          <div id="phaseName">等待数据…</div>
          <div id="phaseFb"></div>
        </div>
        <div id="treeSel"><span>树：</span>
          <button data-tree="主链" class="act" aria-pressed="true">主链（任务）</button>
          <button data-tree="遥控测试链" aria-pressed="false">遥控测试链</button>
        </div>
        <div id="waiting">等待 /grasp_hexapod/bt_state……<br>
          灰显为完整树模板。请启动运行器：<b>run_real_bt.py</b>（实机）/ <b>bt_mock_world.py</b>（联调）。</div>
        <div id="treeWrap"></div>
      </section>
    </div>
    <aside id="sideCol" aria-label="机器人控制面板">
      <div class="sideInner" id="sideA">
        <div class="card" id="modeCard">
          <h3>模式控制 <small>/grasp_hexapod/switch_mode · 抢占式仲裁</small></h3>
          <p class="note">行为树/遥控模式下均可手动切换（进行中请求被立即终结，WAIT_B 安全门只接受 home）；响应为阻塞式最终结果。</p>
          <div id="modeGrid" class="modeGrid"></div>
          <div class="btnrow" style="margin-top:10px">
            <button class="b" data-gripper="open">夹爪 open（松开）</button>
            <button class="b" data-gripper="clamp">夹爪 clamp（夹紧）</button>
          </div>
        </div>
        <details class="card">
          <summary>请求日志 <small id="remoteCmdChip"></small></summary>
          <div class="detailsBody"><div id="modeLog" class="logbox"></div></div>
        </details>
        <details class="card">
          <summary>模拟模式服务 <small>仅仿真 / 调试</small></summary>
          <div class="detailsBody">
            <div class="simrow">
              <div class="desc"><b>看板托管 switch_mode</b>
                <span>每次调用固定等待 N 秒后返回完成，绝不立刻成功；不同模式互相抢占。真实执行端在运行时请勿开启。</span></div>
              <button type="button" class="sw" id="simModeSw" role="switch" aria-checked="false" aria-label="模拟模式服务"></button>
            </div>
            <div class="btnrow" style="margin-top:10px; align-items:center">
              <label>延迟
                <input type="number" id="simModeDelay" min="0" max="600" step="1"> 秒
              </label>
              <button class="b" id="simModeDelayBtn">应用延迟</button>
            </div>
            <p class="note" id="simModeNote"></p>
          </div>
        </details>
        <details class="card" id="simCard">
          <summary>模拟注入 <small>周期发布仿真状态</small></summary>
          <div class="detailsBody">
            <p class="note">开关周期发布（传感器 2Hz / 编码器 2Hz / RTK 1Hz），停用即停发。真实驱动在运行时会与真实帧互相覆盖。</p>
            <div class="simrow"><div class="desc"><b>传感器自检通过</b>
              <span>/sensor_health 六路全在线 2Hz + 编码器帧 → 放行 IsSensorDataOk / WaitSensorsReady</span></div>
              <button type="button" class="sw" data-sim-toggle="sensors" role="switch" aria-checked="false" aria-label="传感器自检通过"></button></div>
            <div class="simrow"><div class="desc"><b>落地确认</b>
              <span>/encoder_state 开=landed true（135°）/ 关=false，随传感器帧 2Hz → 放行 IsLandingConfirmed</span></div>
              <button type="button" class="sw" data-sim-toggle="landed" role="switch" aria-checked="false" aria-label="落地确认"></button></div>
            <div class="simrow"><div class="desc"><b>RTK 精准</b>
              <span>/fix 对角协方差 0.01 m²（阈值 0.04）1Hz → 放行 WaitRtkPrecise</span></div>
              <button type="button" class="sw" data-sim-toggle="rtk" role="switch" aria-checked="false" aria-label="RTK 精准"></button></div>
          </div>
        </details>
        <details class="card">
          <summary>一次性注入 <small>单帧调试</small></summary>
          <div class="detailsBody">
            <div class="btnrow">
              <button class="b" data-sim-once="sensors_ok">全健康帧</button>
              <button class="b" data-sim-once="landed">确认落地</button>
              <button class="b" data-sim-once="not_landed">未落地</button>
              <button class="b" data-sim-once="rtk_good">RTK 良好帧</button>
              <button class="b warn" data-sim-once="rtk_bad">RTK 超限帧</button>
              <button class="b warn" data-sim-once="sensor_bad_imu">imu 异常</button>
              <button class="b warn" data-sim-once="sensor_bad_gps">gps 异常</button>
              <button class="b warn" data-sim-once="sensor_bad_rtk">rtk 异常</button>
              <button class="b warn" data-sim-once="sensor_bad_servo">servo 异常</button>
              <button class="b warn" data-sim-once="sensor_bad_stereo">stereo 异常</button>
              <button class="b warn" data-sim-once="sensor_bad_mono">mono 异常</button>
            </div>
            <p class="note">分路异常 → IsSensorDataOk 停走保持；恢复点「全健康帧」或开持续开关。</p>
          </div>
        </details>
        <details class="card">
          <summary>注入日志</summary>
          <div class="detailsBody"><div id="simLog" class="logbox"></div></div>
        </details>
      </div><!-- /sideA -->
      <div class="sideInner" id="sideB">
        <div class="card" id="camCard">
          <h3>相机 <small>MJPEG · 压缩直通优先</small></h3>
          <div id="camWrap">
            <img id="camImg" alt="未开启">
            <div id="camOff">相机未开启<small>点击下方「开启画面」开始 MJPEG 拉流</small></div>
            <button id="camZoom" type="button" title="放大画面" aria-label="放大相机画面">⤢</button>
          </div>
          <div class="btnrow" style="margin-top:10px">
            <button class="b" id="camBtn">开启画面</button>
          </div>
          <div class="btnrow" id="camCtrl" style="margin-top:8px">
            <span class="camgrp">来源</span>
            <button class="b" data-cam-src="color">彩色</button>
            <button class="b" data-cam-src="tag">Tag 框图</button>
            <span class="camgrp">画质</span>
            <button class="b" data-cam-q="raw">原画</button>
            <button class="b" data-cam-q="std">标准</button>
            <button class="b" data-cam-q="smooth">流畅</button>
            <span class="camgrp">帧率</span>
            <button class="b" data-cam-fps="2">2</button>
            <button class="b" data-cam-fps="5">5</button>
            <button class="b" data-cam-fps="8">8</button>
            <button class="b" data-cam-fps="15">15</button>
          </div>
          <p class="note" id="camNote">默认关闭；开启后看板订阅相机推流，无人观看自动退订。Tag 框图需 AprilTag 检测器在运行。</p>
        </div>
        <div class="card" id="loraLinkCard">
          <h3>LoRa 链路 <small>地面站仿真（/remote 定位到此）</small></h3>
          <div class="btnrow">
            <button class="b" data-link="pty">PTY 虚拟串口</button>
            <button class="b" data-link="topic">话题直发</button>
            <button class="b warn" data-link="off">关闭</button>
          </div>
          <div id="ptyBox" style="display:none; margin-top:10px;">
            <div class="pathline" id="ptyPath">—</div>
            <p class="note">真实 lora_node 从上述虚拟串口收发（完整串口协议+校验）。启动命令：<br>
              <span id="spawnCmd"></span></p>
            <label><input type="checkbox" id="spawnChk"> 自动拉起 lora_node（子进程，随看板退出）</label>
          </div>
          <p class="note" id="linkNote"></p>
          <div class="linkstat">
            <span id="lstatTx" class="chip">TX 0</span>
            <span id="lstatRx" class="chip">RX 0</span>
            <span id="lstatDrop" class="chip">丢帧 0</span>
            <span id="lstatLast" class="chip">最近RX —</span>
          </div>
        </div>
        <div class="card">
          <h3>发布模式 <small>命令经当前 LoRa 链路下发</small></h3>
          <div id="autoBox">
            <button type="button" class="sw" id="autoSw" role="switch" aria-checked="false" aria-label="自动放行模式"></button>
            <b id="autoLabel">手动模式</b>
            <div id="autoText">命令按钮中<b>亮起</b>的为当前步骤可发命令，点击发布</div>
          </div>
          <div class="rbtns" id="cmdBtns"></div>
          <p class="note" id="remoteHint"></p>
          <div class="btnrow" style="margin-top:10px">
            <button class="b warn" id="bogusBtn">发送非法命令 BOGUS（测试失败回退）</button>
          </div>
        </div>
        <div class="card">
          <h3>机器人状态 <small>bt_state + STA 回传</small></h3>
          <p class="note statusLine">阶段 <b id="rPhase">—</b> · 任务 <b id="rMission">—</b> · 根 <b id="rRoot">—</b></p>
          <table class="staTable"><thead><tr><th>时间</th><th>STA 状态</th><th>x</th><th>y</th></tr></thead>
            <tbody id="staBody"></tbody></table>
        </div>
        <details class="card">
          <summary>帧日志 <small>含校验和原文</small></summary>
          <div class="detailsBody"><div id="frameLog" class="logbox flog"></div></div>
        </details>
        <details class="card">
          <summary>放行日志</summary>
          <div class="detailsBody"><div id="autoLog" class="logbox"></div></div>
        </details>
        <details class="card">
          <summary>事件日志 <small id="eventLogCount"></small></summary>
          <div class="detailsBody">
            <div id="eventLogFilters" class="btnrow" style="margin-bottom:10px">
              <button class="b on" data-logf="all">全部</button>
              <button class="b" data-logf="mode">模式</button>
              <button class="b" data-logf="lora">LoRa</button>
              <button class="b" data-logf="auto">放行</button>
              <button class="b" data-logf="sim">注入</button>
            </div>
            <div id="eventLog" class="logbox"></div>
          </div>
        </details>
      </div><!-- /sideB -->
    </aside>
  </div>
</div>

<div id="viewJoy" role="tabpanel" aria-labelledby="tabJoy">
  <div id="joyStatus">
    <span id="joyLink" class="chip"><small>/joy 状态 —</small></span>
    <span id="joySend" class="chip"><small>上报 —</small></span>
  </div>
  <div id="joyBtns">
    <button class="pad" data-btn="0">A<small>使能</small></button>
    <button class="pad" data-btn="1">B<small>复位</small></button>
    <button class="pad" data-btn="2">X<small>攀爬</small></button>
    <button class="pad" data-btn="3">Y<small>对接</small></button>
  </div>
  <div id="joyDpad">
    <button class="dp" data-dpad="up">▲<small>上</small></button>
    <button class="dp" data-dpad="left">◀<small>左</small></button>
    <button class="dp" data-dpad="right">▶<small>右</small></button>
    <button class="dp" data-dpad="down">▼<small>下</small></button>
  </div>
  <div id="joySticks">
    <div class="stickBox">
      <div class="stick" id="stickL"><div class="knob"></div></div>
      <div class="stickLabel">左摇杆 · 行走 <span id="valL">(0.00, 0.00)</span></div>
    </div>
    <div class="stickBox">
      <div class="stick" id="stickR"><div class="knob"></div></div>
      <div class="stickLabel">右摇杆 · 转向 <span id="valR">(0.00, 0.00)</span></div>
    </div>
  </div>
  <div id="joyHint">原始帧发布到 /joy（axes[8] buttons[11]：轴 0/1=左摇杆、3=右摇杆转向、
    6/7=十字键，方向与实机一致：左/前=+1 右/后=-1；键 A/B/X/Y=使能/复位/攀爬/对接）<br>
    键盘调试：WASD=左摇杆，Q/E=转向，方向键=十字键，1/2/3/4=A/B/X/Y</div>
</div>
<div id="camOverlay">
  <button id="camShrink">✕ 收起（Esc）</button>
</div>
<div id="toast"></div>
<footer>自动刷新 1s · bt_dashboard v3</footer>
<script>
"use strict";
var COLORS = { RUNNING:"#2563eb", SUCCESS:"#16a34a", FAILURE:"#dc2626", INVALID:"#94a3b8" };
var MARKS  = { RUNNING:"●", SUCCESS:"✓", FAILURE:"✗", INVALID:"·" };
var TEMPLATES = __TEMPLATES_JSON__;
var MODE_DEFS = __MODES_JSON__;
var REMOTE_CMDS = __CMDS_JSON__;

function esc(s){ return (s==null?"":String(s)).replace(/[&<>"']/g,
  function(c){ return {"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]; }); }
function hms(t){ return t ? new Date(t*1000).toLocaleTimeString() : "--:--:--"; }
function setChip(el, label, value, color){
  el.innerHTML = "<span class='st' style='background:" + (color || COLORS[value] || "#64748b") +
    "'></span>" + label + " " + esc(value||"—");
}
var toastTimer = null;
function toast(msg, ok){
  var t = document.getElementById("toast");
  t.textContent = msg;
  t.className = "show" + (ok ? "" : " bad");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(function(){ t.className = ""; }, 2600);
}
function setSwitch(el, on){
  if (!el) return;
  el.classList.toggle("on", !!on);
  el.setAttribute("aria-checked", on ? "true" : "false");
}
function post(path, body){
  return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" },
                       body: JSON.stringify(body) })
    .then(function(r){ return r.json(); });
}

/* ---- 页签切换（主控台=树+模式控制+模拟注入+远端链路同屏；/remote 滚动定位） ---- */
var VIEWS = ["bt","joy"];
var TAB_OF = { bt:"tabBt", joy:"tabJoy" };
var BOX_OF = { bt:"viewBt", joy:"viewJoy" };
var curView = "bt", joyActive = false;
function showView(name){
  if (VIEWS.indexOf(name) < 0) name = "bt";
  var wasJoy = joyActive;
  joyActive = (name === "joy");
  VIEWS.forEach(function(v){
    var el = document.getElementById(BOX_OF[v]);
    el.style.display = (v === name) ? (v === "joy" ? "flex" : "block") : "none";
    if (v !== "joy") el.classList.toggle("view", true);
  });
  VIEWS.forEach(function(v){
    var tab = document.getElementById(TAB_OF[v]);
    var selected = (v === name);
    tab.className = selected ? "act" : "";
    tab.setAttribute("aria-selected", selected ? "true" : "false");
    tab.tabIndex = selected ? 0 : -1;
  });
  document.body.className = joyActive ? "joy" : "";
  if (("#" + name) !== location.hash)
    history.replaceState(null, "", "#" + name);
  curView = name;
  if (wasJoy && !joyActive) joyRelease(true);
}
VIEWS.forEach(function(v, index){
  var tab = document.getElementById(TAB_OF[v]);
  tab.addEventListener("click", function(){ showView(v); });
  tab.addEventListener("keydown", function(e){
    var next = null;
    if (e.key === "ArrowRight") next = (index + 1) % VIEWS.length;
    if (e.key === "ArrowLeft") next = (index + VIEWS.length - 1) % VIEWS.length;
    if (e.key === "Home") next = 0;
    if (e.key === "End") next = VIEWS.length - 1;
    if (next == null) return;
    e.preventDefault();
    showView(VIEWS[next]);
    document.getElementById(TAB_OF[VIEWS[next]]).focus();
  });
});
function scrollToCard(id){
  var el = document.getElementById(id);
  if (el && el.scrollIntoView) el.scrollIntoView({ block:"start", behavior:"smooth" });
}
function openHashTarget(name){
  if (name === "tree") scrollToCard("treeCard");
  if (name === "modes") scrollToCard("modeCard");
  if (name === "lora") scrollToCard("loraLinkCard");
  if (name === "sim"){
    var card = document.getElementById("simCard");
    if (card) card.open = true;
    scrollToCard("simCard");
  }
}
window.addEventListener("hashchange", function(){
  var name = location.hash.replace("#", "");
  if (name === "joy"){ showView("joy"); return; }
  showView("bt");
  if (["tree", "modes", "lora", "sim"].indexOf(name) >= 0)
    setTimeout(function(){ openHashTarget(name); }, 50);
});

/* ---- 行为树页：完整树渲染（实时数据优先，无数据用静态模板灰显） ---- */
var treeChoice = "主链";
document.querySelectorAll("#treeSel button").forEach(function(b){
  b.addEventListener("click", function(){
    treeChoice = b.dataset.tree;
    document.querySelectorAll("#treeSel button").forEach(function(x){
      var selected = (x === b);
      x.className = selected ? "act" : "";
      x.setAttribute("aria-pressed", selected ? "true" : "false"); });
    lastTreeSig = "";           // 强制重渲染
    pollOnce();
  });
});
function buildHierarchy(nodes){
  var root = { n: nodes[0], children: [] }, stack = [root];
  for (var i = 1; i < nodes.length; i++){
    var nd = nodes[i];
    while (stack.length > 1 && stack[stack.length-1].n.depth >= nd.depth) stack.pop();
    var item = { n: nd, children: [] };
    stack[stack.length-1].children.push(item);
    stack.push(item);
  }
  return root;
}
function markPath(item, activeName){
  var hit = (item.n.status === "RUNNING" && item.n.name === activeName);
  item.children.forEach(function(c){ if (markPath(c, activeName)) hit = true; });
  item.onpath = hit;
  return hit;
}
function nodeHtml(item, hasActive){
  var n = item.n;
  var cls = "node r-" + String(n.status||"INVALID").toLowerCase();
  if (hasActive){ cls += item.onpath ? " onpath" : " dimmed"; }
  if (n.status === "RUNNING" && n.name === window.__activeName) cls += " cur";
  var mark = item.children.length ? "<span class='branch-mark'>▾</span>" : "";
  var dot = "<span class='dot" + (n.status==="RUNNING" ? " pulse" : "") +
    "' style='background:" + (COLORS[n.status]||"#64748b") + "'></span>";
  var fb = n.feedback ? "<div class='fb'>" + esc(n.feedback) + "</div>" : "";
  return "<li><div class='" + cls + "'>" + mark + dot +
    "<span class='nm'>" + esc(n.name) + "</span>" +
    "<span class='curtag'>当前</span>" + fb + "</div>" +
    (item.children.length
      ? "<ul>" + item.children.map(function(c){ return nodeHtml(c, hasActive); }).join("") + "</ul>"
      : "") + "</li>";
}
var lastTreeSig = "", lastScrollPhase = "";
function renderTree(nodes, activeName){
  var w = document.getElementById("treeWrap");
  if (!nodes || !nodes.length){ w.innerHTML = ""; return; }
  var sig = nodes.map(function(n){ return n.name + "|" + n.status; }).join(";") + "#" + activeName;
  if (sig === lastTreeSig) return;
  lastTreeSig = sig;
  window.__activeName = activeName;
  var root = buildHierarchy(nodes);
  var hasActive = nodes.some(function(n){ return n.status === "RUNNING"; });
  if (hasActive) markPath(root, activeName);
  w.innerHTML = "<ul class='tree'>" + nodeHtml(root, hasActive) + "</ul>";
  if (activeName && activeName !== lastScrollPhase){
    lastScrollPhase = activeName;
    var cur = w.querySelector(".node.cur");
    if (cur && cur.scrollIntoView) cur.scrollIntoView({block:"center", behavior:"smooth"});
  }
}
function renderBt(d){
  var bt = d.bt || {};
  document.getElementById("waiting").style.display = bt.waiting ? "block" : "none";
  document.getElementById("staleBar").style.display = bt.stale ? "block" : "none";
  setChip(document.getElementById("chipRoot"), "树状态", bt.root_status);
  setChip(document.getElementById("chipMission"),
          "任务结果", bt.mission_status || "—",
          (bt.mission_status === "FAILED") ? "#ef4444" :
          ((bt.mission_status === "DONE") ? "#22c55e" : undefined));
  document.getElementById("chipTime").innerHTML = "<small>" + hms(bt.received) + "</small>";
  document.getElementById("phaseName").textContent =
    bt.active_phase || (bt.waiting ? "等待数据…（灰显完整树模板）" : "待命 / 无运行节点");
  document.getElementById("phaseFb").textContent = bt.active_feedback || "";
  var nodes = null;
  if (!bt.waiting && bt.nodes && bt.nodes.length){
    nodes = bt.nodes;
    document.getElementById("treeSel").style.display =
      (TEMPLATES[bt.tree_name] ? "none" : "flex");
  } else {
    var tp = TEMPLATES[treeChoice];
    nodes = tp ? tp.nodes : null;
    document.getElementById("treeSel").style.display = "flex";
  }
  document.querySelectorAll("#treeSel button").forEach(function(x){
    var selected = (x.dataset.tree === treeChoice);
    x.className = selected ? "act" : "";
    x.setAttribute("aria-pressed", selected ? "true" : "false"); });
  renderTree(nodes, bt.active_phase);
}

/* ---- 模式控制页 ---- */
(function(){
  var host = document.getElementById("modeGrid"), html = "";
  MODE_DEFS.forEach(function(m){
    html += "<button class='mode' data-mode='" + m.mode + "' title='" + esc(m.full) +
      "'>" + esc(m.label) + "<small>" + esc(m.mode) + "</small></button>";
  });
  host.innerHTML = html;
  host.addEventListener("click", function(ev){
    var b = ev.target.closest("button.mode");
    if (!b || b.disabled) return;
    post("mode", { mode: b.dataset.mode }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
  document.querySelectorAll("button[data-gripper]").forEach(function(b){
    b.addEventListener("click", function(){
      post("gripper", { action: b.dataset.gripper }).then(function(res){
        toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
      }).catch(function(){ toast("请求失败", false); });
    });
  });
  document.getElementById("simModeSw").addEventListener("click", function(){
    var ss = (window.__lastData && window.__lastData.mode &&
              window.__lastData.mode.sim_service) || {};
    post("mode_sim", { on: !ss.on }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
  document.getElementById("simModeDelayBtn").addEventListener("click", function(){
    var v = parseFloat(document.getElementById("simModeDelay").value);
    if (isNaN(v) || v < 0){ toast("延迟须为非负数值（秒）", false); return; }
    post("mode_sim", { delay: v }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
})();
function renderModes(d){
  var busy = d.mode && d.mode.busy;
  document.querySelectorAll("button.mode").forEach(function(b){
    b.disabled = !!busy; b.classList.toggle("busy", !!busy); });
  var ss = (d.mode && d.mode.sim_service) || {};
  setSwitch(document.getElementById("simModeSw"), !!ss.on);
  var delayInput = document.getElementById("simModeDelay");
  if (delayInput && document.activeElement !== delayInput && ss.delay_s != null){
    delayInput.value = ss.delay_s;
  }
  var log = (d.mode && d.mode.log) || [];
  document.getElementById("modeLog").innerHTML = log.slice(-12).map(function(e){
    return "<div><span class='t'>" + hms(e.t) + "</span>" +
      (e.ok ? "<span class='ok'>✓</span> " : "<span class='bad'>✗</span> ") +
      esc(e.msg) + "</div>";
  }).join("");
  var rc = d.remote_cmd;
  document.getElementById("remoteCmdChip").textContent = rc
    ? "最近 remote_cmd: " + rc.mode + "（" + Math.max(0, Math.round(rc.age_s)) + "s 前）" : "";
}

/* ---- 模拟注入页 ---- */
document.querySelectorAll("[data-sim-toggle]").forEach(function(sw){
  sw.addEventListener("click", function(){
    post("sim", { toggle: sw.dataset.simToggle }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
});
document.querySelectorAll("[data-sim-once]").forEach(function(b){
  b.addEventListener("click", function(){
    post("sim", { once: b.dataset.simOnce }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
});
function renderSim(d){
  var sim = d.sim || {}, tg = sim.toggles || {};
  document.querySelectorAll("[data-sim-toggle]").forEach(function(sw){
    setSwitch(sw, !!tg[sw.dataset.simToggle]); });
  var simActive = Object.keys(tg).some(function(k){ return !!tg[k]; });
  var simBadge = document.getElementById("simBadge");
  if (simBadge) simBadge.classList.toggle("on", simActive);
  var log = sim.log || [];
  document.getElementById("simLog").innerHTML = log.slice(-12).map(function(e){
    return "<div><span class='t'>" + hms(e.t) + "</span>" +
      (e.ok ? "<span class='ok'>✓</span> " : "<span class='bad'>✗</span> ") +
      esc(e.msg) + "</div>";
  }).join("");
}

/* ---- 远端控制台 ---- */
var clockOffset = 0;             // server_now - Date.now()/1000
(function(){
  var host = document.getElementById("cmdBtns"), html = "";
  REMOTE_CMDS.forEach(function(c){
    html += "<button class='cmd' data-op='" + c.op + "' title='" + esc(c.desc) +
      "'>" + esc(c.label) + "<small>" + c.op + "</small>" +
      "<span class='abadge'>自动</span></button>";
  });
  host.innerHTML = html;
  host.addEventListener("click", function(ev){
    var b = ev.target.closest("button.cmd");
    if (!b || b.disabled) return;
    post("lora_tx", { op: b.dataset.op }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
  document.getElementById("bogusBtn").addEventListener("click", function(){
    post("lora_tx", { op: "BOGUS" }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
  document.querySelectorAll("button[data-link]").forEach(function(b){
    b.addEventListener("click", function(){
      post("lora_cfg", { mode: b.dataset.link }).then(function(res){
        toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
      }).catch(function(){ toast("请求失败", false); });
    });
  });
  document.getElementById("autoSw").addEventListener("click", function(){
    post("remote_auto", {}).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
  document.getElementById("spawnChk").addEventListener("change", function(){
    post("lora_cfg", { spawn: this.checked }).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok); pollOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
})();
function renderRemote(d){
  var lora = d.lora || {}, r = d.remote || {};
  clockOffset = d.server_now - Date.now()/1000;
  document.querySelectorAll("button[data-link]").forEach(function(b){
    b.classList.toggle("on", b.dataset.link === lora.mode); });
  var ptyOn = lora.mode === "pty";
  document.getElementById("ptyBox").style.display = ptyOn ? "block" : "none";
  if (ptyOn){
    document.getElementById("ptyPath").textContent =
      "虚拟串口（lora_node 端口）: " + (lora.slave_path || "—");
    document.getElementById("spawnCmd").textContent =
      "rosrun lora lora_node.py _port:=" + (lora.slave_path || "/dev/pts/N");
  }
  var chk = document.getElementById("spawnChk");
  chk.disabled = !ptyOn;
  chk.checked = !!lora.lora_node_on;
  document.getElementById("linkNote").textContent =
    lora.mode === "topic" ? "话题直发：直接发布 /lora/command（勿与真实 lora_node 同时启用）" :
    lora.mode === "off" ? "链路已关闭：命令按钮不可用" : "";
  document.getElementById("lstatTx").textContent = "TX " + (lora.tx || 0);
  document.getElementById("lstatRx").textContent = "RX " + (lora.rx || 0);
  document.getElementById("lstatDrop").textContent = "丢帧 " + (lora.dropped || 0);
  document.getElementById("lstatLast").textContent = lora.last_rx_age_s != null
    ? "最近RX " + lora.last_rx_age_s.toFixed(1) + "s 前" : "最近RX —";
  var lc = { off:"#64748b", pty:"#22c55e", topic:"#f59e0b" }[lora.mode] || "#64748b";
  setChip(document.getElementById("chipLink"), "LoRa",
          lora.mode === "pty" ? "PTY" : (lora.mode === "topic" ? "直发" : "关"), lc);
  // 自动/手动
  setSwitch(document.getElementById("autoSw"), !!r.auto_on);
  document.getElementById("autoLabel").textContent = r.auto_on ? "自动模式" : "手动模式";
  // 命令按钮：链路开启才可用；手动模式建议亮起；自动模式待发标记
  var suggest = (!r.auto_on && r.suggest) ? r.suggest.ops : [];
  var armedOp = (r.auto_on && r.pending && r.pending.channel === "lora")
    ? r.pending.value : null;
  document.querySelectorAll("button.cmd").forEach(function(b){
    b.disabled = lora.mode === "off";
    b.classList.toggle("ready", suggest.indexOf(b.dataset.op) >= 0);
    b.classList.toggle("armed", b.dataset.op === armedOp);
  });
  document.getElementById("remoteHint").textContent =
    (!r.auto_on && r.suggest) ? r.suggest.hint : (r.auto_on
      ? "自动放行：收到状态反馈后 " + AUTO_DELAY_STR + "s 自动发送当前步骤的通过命令（LoRa 步骤走串口，传感器步骤走模拟话题）"
      : "");
  // 机器人状态 + STA 历史
  document.getElementById("rPhase").textContent = r.phase || "—";
  document.getElementById("rMission").textContent = r.mission || "—";
  document.getElementById("rRoot").textContent = r.root || "—";
  var sta = lora.sta || [];
  document.getElementById("staBody").innerHTML = sta.slice(-8).reverse().map(function(s){
    return "<tr><td>" + hms(s.t) + "</td><td><b>" + esc(s.status) + "</b></td><td>" +
      esc(s.x) + "</td><td>" + esc(s.y) + "</td></tr>";
  }).join("");
  // 帧日志
  var frames = lora.frames || [];
  document.getElementById("frameLog").innerHTML = frames.slice(-12).reverse().map(function(f){
    return "<div class='" + f.dir + "'><span class='t'>" + hms(f.t) + "</span>" +
      (f.dir === "tx" ? "↑TX " : "↓RX ") + esc(f.body) + " <b>*" + esc(f.ck) + "</b>（" +
      esc(f.via) + "）</div>";
  }).join("");
  // 放行日志
  var alog = r.log || [];
  document.getElementById("autoLog").innerHTML = alog.slice(-12).map(function(e){
    return "<div><span class='t'>" + hms(e.t) + "</span>" +
      (e.ok ? "<span class='ok'>✓</span> " : "<span class='bad'>✗</span> ") +
      esc(e.msg) + "</div>";
  }).join("");
  renderAutoText(d);
}
var AUTO_DELAY_STR = "__AUTO_DELAY__";
function renderAutoText(d){
  var r = d.remote || {}, box = document.getElementById("autoText");
  if (!r.auto_on){
    box.innerHTML = "命令按钮中<b>亮起</b>的为当前步骤可发命令，点击发布";
    return;
  }
  if (!r.pending){
    box.innerHTML = "自动放行已开启：<b>等待状态反馈</b>…";
    return;
  }
  var p = r.pending;
  var remain = p.fire_at - (Date.now()/1000 + clockOffset);
  var via = p.channel === "lora" ? "LoRa 串口" : "模拟话题";
  box.innerHTML = "反馈已到（" + esc(p.phase) + "）：<b>" +
    (remain > 0 ? remain.toFixed(1) + "s" : "正在") + "</b>后自动发送 <b>" +
    esc(p.value) + "</b>（" + via + "）";
}
/* ---- 模拟模式服务：执行中剩余时间（deadline 为服务端绝对时刻） ---- */
function renderSimModeText(d){
  var ss = (d.mode && d.mode.sim_service) || {};
  var el = document.getElementById("simModeNote");
  if (!el) return;
  if (ss.on && ss.current){
    var remain = ss.current.deadline - (Date.now()/1000 + clockOffset);
    el.innerHTML = "模拟执行中：<b>" + esc(ss.current.mode) + "</b> · 剩余 " +
      (remain > 0 ? remain.toFixed(0) + "s" : "即将完成");
  } else {
    el.textContent = "";
  }
}
setInterval(function(){                 // 倒计时平滑刷新（不重新拉数据）
  if (curView === "bt" && window.__lastData){
    renderAutoText(window.__lastData);
    renderSimModeText(window.__lastData);
  }
}, 200);

/* ---- 统一事件日志（模式 / LoRa / 放行 / 注入，可筛选） ---- */
var logFilter = "all", lastLogSig = "";
document.querySelectorAll("#eventLogFilters button").forEach(function(b){
  b.addEventListener("click", function(){
    logFilter = b.dataset.logf;
    document.querySelectorAll("#eventLogFilters button").forEach(function(x){
      var selected = (x === b);
      x.classList.toggle("on", selected);
      x.setAttribute("aria-pressed", selected ? "true" : "false");
    });
    lastLogSig = "";
    renderLog(window.__lastData || {});
  });
});
var LOG_SRCS = [
  { key:"mode", label:"模式", get:function(d){ return (d.mode && d.mode.log) || []; } },
  { key:"lora", label:"LoRa", get:function(d){
      return (d.lora && d.lora.frames || []).map(function(f){
        return { t:f.t, ok:true, msg:(f.dir === "tx" ? "↑TX " : "↓RX ")
          + f.body + " *" + f.ck + "（" + f.via + "）" }; }); } },
  { key:"auto", label:"放行", get:function(d){ return (d.remote && d.remote.log) || []; } },
  { key:"sim",  label:"注入", get:function(d){ return (d.sim && d.sim.log) || []; } }
];
function renderLog(d){
  var rows = [];
  LOG_SRCS.forEach(function(s){
    if (logFilter !== "all" && logFilter !== s.key) return;
    s.get(d).forEach(function(e){
      rows.push({ t:e.t, ok:e.ok, key:s.key, label:s.label, msg:e.msg }); });
  });
  rows.sort(function(a, b){ return a.t - b.t; });
  rows = rows.slice(-80).reverse();
  var sig = rows.length + "|" + logFilter + "|" +
    (rows.length ? rows[0].t : 0) + "|" + (rows.length ? rows[rows.length - 1].t : 0);
  if (sig === lastLogSig) return;
  lastLogSig = sig;
  document.getElementById("eventLog").innerHTML = rows.map(function(e){
    return "<div class='lg-row'><span class='lg-t'>" + hms(e.t) + "</span>" +
      "<span class='lg-src " + e.key + "'>" + e.label + "</span>" +
      "<span class='" + (e.ok ? "lg-ok'>✓" : "lg-bad'>✗") + "</span>" +
      "<span class='lg-msg'>" + esc(e.msg) + "</span></div>";
  }).join("");
  document.getElementById("eventLogCount").textContent =
    rows.length ? rows.length + " 条" : "";
}

/* ---- 主渲染 + 1s 轮询（载荷未变跳过） ---- */
function render(d){
  window.__lastData = d;
  renderBt(d);
  renderModes(d);
  renderSim(d);
  renderRemote(d);
  renderSimModeText(d);
  renderLog(d);
}
var inflight = false, lastPayload = "";
function pollOnce(){
  if (inflight) return;
  inflight = true;
  fetch("state.json", { cache: "no-store" })
    .then(function(r){ return r.text(); })
    .then(function(txt){
      inflight = false;
      if (txt === lastPayload) return;
      lastPayload = txt;
      render(JSON.parse(txt));
    })
    .catch(function(){ inflight = false; });
}
setInterval(pollOnce, 1000);

/* ---- 资源监测 chips（/sys.json 独立 1s 轮询，不影响 state.json 缓存节奏） ---- */
function sysColor(p){
  p = p || 0;
  return p >= 85 ? "#dc2626" : (p >= 60 ? "#ea580c" : "#16a34a");
}
function tempColor(t){
  return t >= 85 ? "#dc2626" : (t >= 72 ? "#ea580c" : "#16a34a");
}
function pctTxt(v){ return (v == null ? "—" : Math.round(v) + "%"); }
function gbTxt(v){ return (v == null ? "—" : v.toFixed(1) + "G"); }
function setSysChip(id, html, title){
  var el = document.getElementById(id);
  el.innerHTML = "<small>" + html + "</small>";
  el.title = title || "";
}
function renderSys(d){
  renderCamera(d.camera);
  var s = d.sys;
  if (!s) return;
  var tipHist = "";
  if (s.hist && s.hist.length > 1){
    var cs = s.hist.map(function(x){ return x.cpu; })
                   .filter(function(x){ return x != null; });
    if (cs.length > 1) tipHist = " · 近" + cs.length + "秒 CPU " +
      Math.round(Math.min.apply(null, cs)) + "–" +
      Math.round(Math.max.apply(null, cs)) + "%";
  }
  setSysChip("chipCpu",
    "CPU <b style='color:" + sysColor(s.cpu) + "'>" + pctTxt(s.cpu) + "</b>",
    "1分钟负载 " + (s.load1 == null ? "—" : s.load1.toFixed(2)) + tipHist);
  setSysChip("chipMem",
    "内存 <b style='color:" + sysColor(s.mem_pct) + "'>" + pctTxt(s.mem_pct) + "</b>",
    "已用 " + gbTxt(s.mem_used_gb) + " / " + gbTxt(s.mem_total_gb));
  setSysChip("chipTemp",
    "<b style='color:" + (s.temp_max == null ? "#64748b" : tempColor(s.temp_max)) + "'>" +
    (s.temp_max == null ? "—°C" : s.temp_max.toFixed(0) + "°C") + "</b>",
    (s.temps || []).map(function(z){
      return z.zone + " " + z.temp.toFixed(1) + "°C"; }).join(" · "));
  setSysChip("chipDisk",
    "磁盘 <b style='color:" + sysColor(s.disk_pct) + "'>" + pctTxt(s.disk_pct) + "</b>",
    "已用 " + gbTxt(s.disk_used_gb) + " / " + gbTxt(s.disk_total_gb) + "（/ 根分区）");
  setSysChip("chipSelf",
    "看板 <b>" + pctTxt(s.self_cpu) + " · " +
    (s.self_rss_mb == null ? "—" : Math.round(s.self_rss_mb) + "M") + "</b>",
    "看板进程自身：CPU " + pctTxt(s.self_cpu) + " · 内存 " +
    (s.self_rss_mb == null ? "—" : s.self_rss_mb.toFixed(1) + " MB"));
}
var sysInflight = false, lastSysPayload = "";
function pollSysOnce(){
  if (sysInflight) return;
  sysInflight = true;
  fetch("sys.json", { cache: "no-store" })
    .then(function(r){ return r.text(); })
    .then(function(txt){
      sysInflight = false;
      if (txt === lastSysPayload) return;
      lastSysPayload = txt;
      renderSys(JSON.parse(txt));
    })
    .catch(function(){ sysInflight = false; });
}
setInterval(pollSysOnce, 1000);

/* ---- 虚拟手柄（/joy 原始帧，与实体手柄同话题同格式） ---- */
var joyState = { axes:[0,0,0,0,0,0,0,0], buttons:[0,0,0,0,0,0,0,0,0,0,0] };
function padFrame(){ return { axes: joyState.axes.slice(), buttons: joyState.buttons.slice() }; }
function makeStick(el, axH, axV, valEl){
  var knob = el.querySelector(".knob");
  function apply(dx, dy){
    dx = Math.max(-1, Math.min(1, dx));
    dy = Math.max(-1, Math.min(1, dy));
    var R = el.getBoundingClientRect().width * 0.28;
    knob.style.transform = "translate(" + (dx*R).toFixed(1) + "px," + (dy*R).toFixed(1) + "px)";
    joyState.axes[axH] = -dx;      // 与实机一致：左推=+1、右推=-1
    joyState.axes[axV] = -dy;      // 屏幕向上推 = +1（前推为正）
    if (valEl) valEl.textContent = "(" + (-dx).toFixed(2) + ", " + (-dy).toFixed(2) + ")";
  }
  function fromEvent(e){
    var r = el.getBoundingClientRect(), R = r.width / 2;
    apply((e.clientX - r.left - R) / R, (e.clientY - r.top - R) / R);
  }
  el.addEventListener("pointerdown", function(e){
    try { el.setPointerCapture(e.pointerId); } catch (err) {}
    el.classList.add("live");
    fromEvent(e);
    e.preventDefault();
  });
  el.addEventListener("pointermove", function(e){
    if (!el.classList.contains("live")) return;
    fromEvent(e);
    e.preventDefault();
  });
  function end(){ el.classList.remove("live"); apply(0, 0); }
  el.addEventListener("pointerup", end);
  el.addEventListener("pointercancel", end);
  return { release: function(){
    el.classList.remove("live");
    knob.style.transform = "translate(0px, 0px)";
    if (valEl) valEl.textContent = "(0.00, 0.00)";
  } };
}
var stickL = makeStick(document.getElementById("stickL"), 0, 1, document.getElementById("valL"));
var stickR = makeStick(document.getElementById("stickR"), 3, 4, document.getElementById("valR"));
(function(){
  document.querySelectorAll("button.pad").forEach(function(b){
    var idx = parseInt(b.dataset.btn, 10);
    function press(on){
      joyState.buttons[idx] = on ? 1 : 0;
      b.classList.toggle("on", on);
    }
    b.addEventListener("pointerdown", function(e){
      try { b.setPointerCapture(e.pointerId); } catch (err) {}
      press(true); e.preventDefault();
    });
    b.addEventListener("pointerup", function(){ press(false); });
    b.addEventListener("pointercancel", function(){ press(false); });
    b.addEventListener("contextmenu", function(e){ e.preventDefault(); });
  });
})();
var dpadState = { up:false, down:false, left:false, right:false };
function dpadApply(){
  joyState.axes[6] = dpadState.left ? 1 : (dpadState.right ? -1 : 0);
  joyState.axes[7] = dpadState.up ? 1 : (dpadState.down ? -1 : 0);
}
(function(){
  document.querySelectorAll("button.dp").forEach(function(b){
    var key = b.dataset.dpad;
    function press(on){
      dpadState[key] = on;
      b.classList.toggle("on", on);
      dpadApply();
    }
    b.addEventListener("pointerdown", function(e){
      try { b.setPointerCapture(e.pointerId); } catch (err) {}
      press(true); e.preventDefault();
    });
    b.addEventListener("pointerup", function(){ press(false); });
    b.addEventListener("pointercancel", function(){ press(false); });
    b.addEventListener("contextmenu", function(e){ e.preventDefault(); });
  });
})();
var KEYMAP = { w:"ax1+", s:"ax1-", a:"ax0-", d:"ax0+",
               arrowup:"dpup", arrowdown:"dpdown",
               arrowleft:"dpleft", arrowright:"dpright",
               q:"ax3-", e:"ax3+", "1":"b0", "2":"b1", "3":"b2", "4":"b3" };
var keyDown = {};
function keyRebuild(){
  function axis(pos, neg){ return (keyDown[pos] ? 0.9 : 0) - (keyDown[neg] ? 0.9 : 0); }
  joyState.axes[0] = axis("ax0-", "ax0+");
  joyState.axes[1] = axis("ax1+", "ax1-");
  joyState.axes[3] = axis("ax3-", "ax3+");
  for (var i = 0; i < 4; i++) joyState.buttons[i] = keyDown["b" + i] ? 1 : 0;
  ["up","down","left","right"].forEach(function(dd){
    if (("dp" + dd) in keyDown) dpadState[dd] = !!keyDown["dp" + dd];
  });
  dpadApply();
}
document.addEventListener("keydown", function(e){
  var k = KEYMAP[e.key.toLowerCase()];
  if (!k || keyDown[k]) return;
  e.preventDefault();
  keyDown[k] = true;
  keyRebuild();
});
document.addEventListener("keyup", function(e){
  var k = KEYMAP[e.key.toLowerCase()];
  if (!k) return;
  keyDown[k] = false;
  keyRebuild();
});
var joySendOk = null;
function postJoy(body, opts){
  var init = { method: "POST", headers: { "Content-Type": "application/json" },
               body: JSON.stringify(body) };
  if (opts) Object.keys(opts).forEach(function(k){ init[k] = opts[k]; });
  return fetch("joy", init)
    .then(function(r){ return r.json(); })
    .then(function(res){ joySendOk = true; return res; })
    .catch(function(){ joySendOk = false; return null; });
}
function joyRelease(send){
  joyState.axes = [0,0,0,0,0,0,0,0];
  joyState.buttons = [0,0,0,0,0,0,0,0,0,0,0];
  stickL.release();
  stickR.release();
  document.querySelectorAll("button.pad.on, button.dp.on").forEach(function(b){
    b.classList.remove("on");
  });
  dpadState = { up:false, down:false, left:false, right:false };
  keyDown = {};
  if (send) postJoy(padFrame(), { keepalive: true });
}
setInterval(function(){
  if (joyActive) postJoy(padFrame());
}, 50);
window.addEventListener("pagehide", function(){ if (joyActive) joyRelease(true); });
document.addEventListener("visibilitychange", function(){
  if (document.hidden && joyActive) joyRelease(true);
});
setInterval(function(){
  if (!joyActive) return;
  fetch("joy.json", { cache: "no-store" })
    .then(function(r){ return r.json(); })
    .then(function(st){
      var subs = st.subscribers || 0;
      document.getElementById("joyLink").innerHTML =
        "<span class='st' style='background:" + (subs > 0 ? "#22c55e" : "#f59e0b") +
        "'></span>/joy 订阅 " + subs + (subs > 0 ? "（链路通）" : "（未启动遥控链）");
      document.getElementById("joySend").innerHTML =
        "<span class='st' style='background:" + (joySendOk ? "#16a34a" : "#dc2626") +
        "'></span>上报 " + (joySendOk ? "正常 ~20Hz" : "失败");
    })
    .catch(function(){});
}, 1000);

/* ---- 相机 MJPEG ---- */
var camOpen = false;
var camImgEl = document.getElementById("camImg");
/* ---- 相机来源/画质/帧率（服务端单一配置；/sys.json 1s 轮询内渲染） ---- */
document.querySelectorAll("[data-cam-src],[data-cam-q],[data-cam-fps]").forEach(function(b){
  b.addEventListener("click", function(){
    var body = {};
    if (b.dataset.camSrc) body.source = b.dataset.camSrc;
    if (b.dataset.camQ) body.quality = b.dataset.camQ;
    if (b.dataset.camFps) body.fps = parseFloat(b.dataset.camFps);
    post("camera_cfg", body).then(function(res){
      toast(res.ok ? "✔ " + res.msg : "✘ " + res.msg, res.ok);
      pollSysOnce();
    }).catch(function(){ toast("请求失败", false); });
  });
});
function renderCamera(cam){
  var host = document.getElementById("camCtrl");
  if (!host) return;
  var has = !!cam;
  document.querySelectorAll("[data-cam-src]").forEach(function(b){
    var selected = has && b.dataset.camSrc === cam.source;
    var unavailable = b.dataset.camSrc === "tag" && (!cam || !cam.tag_available);
    b.classList.toggle("on", selected);
    b.setAttribute("aria-pressed", selected ? "true" : "false");
    b.disabled = !has || unavailable;
    b.title = unavailable ? "AprilTag 检测器未运行，无法切换" : "";
  });
  document.querySelectorAll("[data-cam-q]").forEach(function(b){
    var selected = has && b.dataset.camQ === cam.quality;
    b.classList.toggle("on", selected);
    b.setAttribute("aria-pressed", selected ? "true" : "false");
    b.disabled = !has;
  });
  document.querySelectorAll("[data-cam-fps]").forEach(function(b){
    var selected = has && parseFloat(b.dataset.camFps) === cam.fps_cap;
    b.classList.toggle("on", selected);
    b.setAttribute("aria-pressed", selected ? "true" : "false");
    b.disabled = !has;
  });
  var note = document.getElementById("camNote");
  if (!has){
    note.textContent = "相机服务不可用（未启动 ROS 相机链路）";
    return;
  }
  note.textContent =
    "源 " + cam.topic + " · " + cam.how + " · 实测 " + cam.measured_fps +
    "fps · " + cam.kbps + " KB/s" + (cam.viewers ? "" : "（未观看）");
}
document.getElementById("camBtn").addEventListener("click", function(){
  var note = document.getElementById("camNote");
  camOpen = !camOpen;
  document.getElementById("camWrap").classList.toggle("live", camOpen);
  if (camOpen){
    // 每次打开都换 URL：浏览器对同 URL 的 multipart 流中断后不会重新拉流
    camImgEl.src = "camera.mjpg?t=" + Date.now();
    this.textContent = "关闭画面";
    note.textContent = "拉流中…";
  } else {
    camImgEl.removeAttribute("src");
    this.textContent = "开启画面";
    note.textContent = "默认关闭；开启后看板订阅相机推 JPEG。关闭画面或无人观看时看板不订阅相机，零开销。";
  }
});
camImgEl.addEventListener("error", function(){
  if (camOpen){
    document.getElementById("camNote").textContent =
      "拉流中断（相机话题无数据或看板正在退出）";
  }
});
document.getElementById("camZoom").addEventListener("click", function(){
  if (!camOpen){ toast("先开启画面再放大", false); return; }
  var ov = document.getElementById("camOverlay");
  ov.classList.add("show");
  // DOM 移动 <img> 不会重载，MJPEG 流不中断（避免为放大再开一条流）
  ov.insertBefore(camImgEl, document.getElementById("camShrink"));
});
function camExitZoom(){
  var ov = document.getElementById("camOverlay");
  if (!ov.classList.contains("show")) return;
  ov.classList.remove("show");
  document.getElementById("camWrap").insertBefore(
    camImgEl, document.getElementById("camZoom"));
}
document.getElementById("camShrink").addEventListener("click", camExitZoom);
document.getElementById("camOverlay").addEventListener("click", function(e){
  if (e.target === this) camExitZoom();   // 点背景空白处收起
});
document.addEventListener("keydown", function(e){
  if (e.key === "Escape") camExitZoom();
});

/* ---- 启动：hash 深链；/remote 滚动定位到远端链路面板 ---- */
var initHash = location.hash.replace("#", "");
showView(initHash === "joy" ? "joy" : "bt");
if (location.pathname.indexOf("remote") >= 0){
  setTimeout(function(){ scrollToCard("loraLinkCard"); }, 600);
} else if (["tree", "modes", "lora", "sim"].indexOf(initHash) >= 0){
  setTimeout(function(){ openHashTarget(initHash); }, 300);
}
pollOnce();
pollSysOnce();
</script>
</body>
</html>
"""


def build_page():
    templates = load_tree_templates()
    return (_PAGE_TEMPLATE
            .replace("__TEMPLATES_JSON__", json.dumps(templates, ensure_ascii=False))
            .replace("__MODES_JSON__", json.dumps(MODE_DEFS, ensure_ascii=False))
            .replace("__CMDS_JSON__", json.dumps(REMOTE_CMDS, ensure_ascii=False))
            .replace("__AUTO_DELAY__", "{:.0f}".format(AUTO_DELAY_S)))


_PAGE_CACHE = None


def get_page():
    global _PAGE_CACHE
    if _PAGE_CACHE is None:
        _PAGE_CACHE = build_page()
    return _PAGE_CACHE


# ---------------------------------------------------------------------------
# 相机 MJPEG 拉流（浏览器无需 ROS，直接看 /camera.mjpg）
# ---------------------------------------------------------------------------
class CameraFeed:
    """相机/标注图 → MJPEG 推流：优先压缩直通，回退 raw 解码重编码。

    取流策略（以资源占用为准）：
    - 优先订阅源话题的 /compressed 子话题。相机彩色流是设备 MJPG，orbbec
      驱动把设备 JPEG 原样发到 /compressed（惰性发布，ob_camera_node
      publishCompressedColorImage）；标注图是 image_transport 发布器，压缩
      子话题按需发布。原画档把字节直接转给浏览器：零解码、零编码、不加载
      OpenCV。
    - /compressed 无发布者，或有发布者但 3 s 未出帧（静默回退），改为订阅
      raw（sensor_msgs/Image）并 cv2 编码。raw 的反序列化固定吃 ~17% 单核，
      只在回退时发生。
    - 标准/流畅档在订阅侧重编码：480p q60 / 半尺寸 q55。
    - 编码约定与本机 orbbec 驱动 image_transport compressed 插件一致：
      rgb8 转 BGR 再 imencode（2026-11-26 用 C++ 探针实测过消费端颜色）；
      压缩路径 imdecode 直接得 BGR，无需再转换。
    - 按观看人数惰性订阅：0 个观看者时退订。cv2 钉死单线程（线程池对 JPEG
      编码是纯开销，实测 23.4 ms → 3.8 ms CPU/帧）。

    画质档 quality：raw=原画（压缩直通；raw 回退时按 q90 编码）、
    std=标准 848x480 q60、smooth=流畅 半尺寸 q55。帧率 fps 丢帧限速，
    页面在 2/5/8/15 间切换。
    """
    CHANNELS = {
        "rgb8": (3, True),   # (通道数, 是否需转 BGR)
        "bgr8": (3, False),
        "mono8": (1, False),
    }
    FPS_CHOICES = (2.0, 5.0, 8.0, 15.0)
    QUALITY_CHOICES = ("raw", "std", "smooth")
    ENCODE = {"raw": (90, None), "std": (60, None), "smooth": (55, 0.5)}

    def __init__(self, color_topic, tag_topic, fps=8.0, quality="raw",
                 log=print, subscribe=None, probe=None):
        fps = float(fps)
        if fps <= 0.0:
            raise SystemExit("~camera_fps 必须大于 0，当前 %g" % fps)
        quality = self._norm_quality(quality)
        if quality is None:
            raise SystemExit("~camera_quality 须为 raw/std/smooth 或整数")
        self._log = log
        self._color_topic = color_topic
        self._tag_topic = tag_topic
        self._source = "color"          # color | tag
        self._q = quality               # raw | std | smooth
        self._fps = fps
        self._min_interval = 1.0 / fps  # 回调线程读取；修改必须整体赋值
        self._subscribe = subscribe or self._ros_subscribe
        self._probe = probe or self._ros_probe
        self._cv2 = None                # 惰性导入，直通路径不加载 OpenCV
        self._np = None
        self._lock = threading.Lock()
        self._subs = []                 # 当前订阅句柄（attach/detach 维护）
        self._mode = None               # compressed | raw（当前订阅侧）
        self._prefer_raw = False        # 压缩静默回退后置 True
        self._viewers = 0
        self._jpeg = b""
        self._gen = 0                   # 帧代号；HTTP 线程据此发现新帧
        self._last_pub = 0.0            # 回调线程专用，锁外读写
        self._frames = collections.deque()   # (monotonic, bytes) 近 5s 统计
        self._probe_cache = (0.0, None)
        self._first_frame_deadline = None    # 压缩静默回退计时

    # ---- 参数与探测 ----
    @classmethod
    def _norm_quality(cls, value):
        if value in cls.QUALITY_CHOICES:
            return value
        try:                    # 兼容旧 ~camera_quality 整数参数：70 → std
            return "std" if int(value) else None
        except (TypeError, ValueError):
            return None

    def _ros_probe(self, topic):
        """master 上 topic 是否有发布者（单槽 5s 缓存；无 master 视为无）。"""
        now = time.time()
        cached_t, cached = self._probe_cache
        if cached is not None and now - cached_t < 5.0 and cached[0] == topic:
            return cached[1]
        ok = False
        try:
            import rosgraph.masterapi
            pubs = rosgraph.masterapi.Master(
                "bt_dash_probe").getSystemState()[0]
            ok = any(name == topic for name, _ in pubs)
        except Exception:  # noqa: BLE001 —— 离线/无 master
            ok = False
        self._probe_cache = (now, (topic, ok))
        return ok

    def _ros_subscribe(self, topic, callback, compressed):
        import rospy
        if compressed:
            from sensor_msgs.msg import CompressedImage
            return rospy.Subscriber(topic, CompressedImage, callback,
                                    queue_size=1, buff_size=1 << 20)
        from sensor_msgs.msg import Image
        # 接收缓冲须显式给大：默认 256 KB 放不下一帧原始图像（约 1.2 MB）
        return rospy.Subscriber(topic, Image, callback,
                                queue_size=1, buff_size=4 << 20)

    def _topic(self):
        return self._tag_topic if self._source == "tag" else self._color_topic

    # ---- 观看者生命周期 ----
    def acquire(self):
        log = None
        with self._lock:
            self._viewers += 1
            if self._viewers == 1:
                log = self._attach_locked()
        if log:
            self._log(log)

    def release(self):
        # 注意：Lock 不可重入。退订必须在本 with 块内一次完成，不得拆出
        # 再入锁的子函数（2026-11-26 版把退订拆进 _unsubscribe() 再取锁，
        # 第一次关闭即死锁并永久持锁，第二次打开的 acquire() 永远等不到
        # 锁 → 请求无响应，表现为“关了再开没画面”）。
        log = None
        with self._lock:
            self._viewers = max(0, self._viewers - 1)
            if self._viewers == 0 and self._subs:
                for sub in self._subs:
                    sub.unregister()
                self._subs = []
                self._mode = None
                self._prefer_raw = False
                self._jpeg = b""
                self._gen = 0
                self._frames.clear()
                log = "camera feed: 无人观看，退订 %s" % self._topic()
        if log:
            self._log(log)

    def _attach_locked(self):
        """按当前 source/quality 订阅（持锁调用；返回锁外日志文本）。"""
        for sub in self._subs:
            sub.unregister()
        self._subs = []
        topic = self._topic()
        use_compressed = (not self._prefer_raw
                          and self._probe(topic + "/compressed"))
        if use_compressed:
            self._subs.append(self._subscribe(topic + "/compressed",
                                              self._on_compressed, True))
            self._mode = "compressed"
        else:
            self._subs.append(self._subscribe(topic, self._on_raw, False))
            self._mode = "raw"
        self._jpeg = b""
        self._gen = 0
        self._frames.clear()
        self._first_frame_deadline = time.monotonic() + 3.0
        return "camera feed: 订阅 %s（%s，画质 %s）" % (
            topic, "压缩" if use_compressed else "raw", self._q)

    # ---- 帧回调（编码在锁外，结果在锁内整体赋值） ----
    def _ensure_cv2(self):
        if self._cv2 is None:
            import cv2
            import numpy
            cv2.setNumThreads(1)
            self._cv2 = cv2
            self._np = numpy

    def _store(self, jpeg, now):
        self._last_pub = now        # 限速判定在回调入口（_on_*），此处记账
        with self._lock:
            self._jpeg = jpeg
            self._gen += 1
            self._frames.append((now, len(jpeg)))
            while self._frames and now - self._frames[0][0] > 5.0:
                self._frames.popleft()

    def _on_compressed(self, msg):
        self._first_frame_deadline = None   # 已出帧，取消静默回退
        now = time.monotonic()
        if now - self._last_pub < self._min_interval:
            return  # 限速：丢弃在解码之前（标准/流畅档不为被丢帧付费）
        if self._q == "raw":
            self._store(bytes(msg.data), now)   # 设备 JPEG 原样转发
            return
        self._ensure_cv2()
        buf = self._np.frombuffer(msg.data, self._np.uint8)
        mat = self._cv2.imdecode(buf, self._cv2.IMREAD_COLOR)
        if mat is None:
            return
        self._encode_store(mat, now)

    def _on_raw(self, msg):
        self._first_frame_deadline = None
        now = time.monotonic()
        if now - self._last_pub < self._min_interval:
            return  # 限速：丢弃在解码之前
        self._ensure_cv2()
        spec = self.CHANNELS.get(msg.encoding)
        if spec is None:
            return
        channels, to_bgr = spec
        buf = self._np.frombuffer(msg.data, self._np.uint8)
        if msg.step == msg.width * channels:  # 无行填充的常规情况
            mat = buf.reshape(msg.height, msg.width, channels)
        else:  # 有行填充时按 step 切掉每行末尾
            mat = buf.reshape(msg.height, msg.step // channels,
                              channels)[:, :msg.width]
        if channels == 1:
            mat = mat.reshape(msg.height, msg.width)
        if to_bgr:
            mat = self._cv2.cvtColor(mat, self._cv2.COLOR_RGB2BGR)
        self._encode_store(mat, now)

    def _encode_store(self, mat_bgr, now):
        quality, scale = self.ENCODE[self._q]
        params = [self._cv2.IMWRITE_JPEG_QUALITY, quality]
        if scale:
            mat_bgr = self._cv2.resize(mat_bgr, None, fx=scale, fy=scale,
                                       interpolation=self._cv2.INTER_AREA)
        ok, encoded = self._cv2.imencode(".jpg", mat_bgr, params)
        if not ok:
            return
        self._store(encoded.tobytes(), now)

    # ---- 运行时配置与守护 ----
    def configure(self, source=None, fps=None, quality=None):
        """运行时切换来源/帧率/画质。返回 (ok, msg, http_code)。"""
        if source is not None and source not in ("color", "tag"):
            return False, "来源须为 color/tag", 400
        if fps is not None:
            try:
                fps = float(fps)
            except (TypeError, ValueError):
                return False, "帧率须为数值", 400
            if fps not in self.FPS_CHOICES:
                return False, "帧率须为 2/5/8/15", 400
        if quality is not None:
            quality = self._norm_quality(quality)
            if quality is None:
                return False, "画质须为 raw/std/smooth", 400
        if source == "tag" and not self._probe(self._tag_topic):
            return False, "tag 画面不可用（AprilTag 检测器未运行）", 409
        log = None
        with self._lock:
            if fps is not None:
                self._fps = fps
                self._min_interval = 1.0 / fps   # 整体赋值，不动 _last_pub
            if quality is not None:
                self._q = quality
            src_changed = source is not None and source != self._source
            if src_changed:
                self._source = source
                self._prefer_raw = False
            if self._viewers > 0 and src_changed:
                log = self._attach_locked()      # 同一 with 块内完成换订阅
        if log:
            self._log(log)
        parts = []
        if source is not None:
            parts.append("来源={}".format(
                "Tag 框图" if source == "tag" else "彩色"))
        if quality is not None:
            parts.append("画质={}".format({"raw": "原画", "std": "标准",
                                           "smooth": "流畅"}[quality]))
        if fps is not None:
            parts.append("帧率={:g}fps".format(fps))
        return True, "相机已切换：{}".format("，".join(parts)), 200

    def check_source(self):
        """1s 守护：tag 源检测器消失切回彩色；压缩静默回退 raw。"""
        log = None
        with self._lock:
            if self._viewers == 0:
                return
            silent = (self._mode == "compressed"
                      and self._first_frame_deadline is not None
                      and time.monotonic() > self._first_frame_deadline)
            if silent and not self._prefer_raw:
                self._prefer_raw = True
                log = self._attach_locked()
            elif (self._source == "tag" and not silent
                  and not self._probe(self._tag_topic)):
                self._source = "color"
                self._prefer_raw = False
                log = self._attach_locked()
        if log:
            self._log(log)

    def latest(self):
        with self._lock:
            return self._jpeg, self._gen

    def view(self):
        with self._lock:
            viewers = self._viewers
            frames = list(self._frames)
            mode, source, q, fps = self._mode, self._source, self._q, self._fps
        now = time.monotonic()
        recent = [(t, n) for t, n in frames if now - t <= 5.0]
        how = {None: "未订阅",
               "compressed": "直通" if q == "raw" else "压缩转码",
               "raw": "raw 编码"}[mode]
        return {
            "source": source, "quality": q, "fps_cap": fps,
            "mode": mode, "how": how, "topic": self._topic(),
            "viewers": viewers,
            "measured_fps": round(len(recent) / 5.0, 1),
            "kbps": round(sum(n for _, n in recent) / 5.0 / 1024.0, 1),
            "tag_available": self._probe(self._tag_topic),
        }


# ---------------------------------------------------------------------------
# HTTP 服务
# ---------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    core = None          # DashboardCore（run/selftest 注入）
    joy = None           # JoyLink
    camera = None        # CameraFeed（run 注入；selftest 保持 None）
    protocol_version = "HTTP/1.1"

    def _respond(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):  # noqa: BLE001
            pass

    def _json(self, code, obj):
        self._respond(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                      "application/json; charset=utf-8")

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html", "/remote"):
            self._respond(200, get_page().encode("utf-8"),
                          "text/html; charset=utf-8")
        elif path == "/state.json":
            if self.core is None:
                self._json(503, {"ok": False, "msg": "core unavailable"})
                return
            self._respond(200, self.core.payload().encode("utf-8"),
                          "application/json; charset=utf-8")
        elif path == "/sys.json":
            if self.core is None:
                self._json(503, {"ok": False, "msg": "core unavailable"})
                return
            self._json(200, {"server_now": time.time(),
                             "sys": self.core.sysmon.view(),
                             "camera": (Handler.camera.view()
                                        if Handler.camera else None)})
        elif path == "/joy.json":
            if self.joy is None:
                self._json(503, {"ok": False, "msg": "joy unavailable"})
                return
            self._json(200, self.joy.view())
        elif path == "/camera.mjpg":
            if Handler.camera is None:
                self.send_error(503, "camera feed unavailable")
                return
            self._camera_mjpeg()
        else:
            self.send_error(404, "not found")

    def _camera_mjpeg(self):
        cam = Handler.camera
        cam.acquire()          # 最后一个观看者断开时在 finally 里退订
        try:
            self.connection.settimeout(10.0)
        except OSError:
            pass  # 半关闭/僵死客户端最迟 10 s 在写处报错退出，释放观看名额
        self.close_connection = True
        try:
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            last_gen = -1
            while True:
                jpg, gen = cam.latest()
                if gen == last_gen or not jpg:
                    time.sleep(0.02)
                    continue
                last_gen = gen
                self.wfile.write(
                    b"--frame\r\nContent-Type: image/jpeg\r\n"
                    b"Content-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass  # 浏览器关页/断开，正常退出路径
        finally:
            cam.release()

    def _body(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
            return json.loads(self.rfile.read(length).decode("utf-8") or "{}"), None
        except Exception:  # noqa: BLE001
            return None, "请求体不是合法 JSON"

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path not in ("/joy", "/mode", "/gripper", "/sim", "/lora_tx",
                        "/lora_cfg", "/remote_auto", "/mode_sim",
                        "/camera_cfg"):
            self.send_error(404, "not found")
            return
        body, err = self._body()
        if err:
            self._json(400, {"ok": False, "msg": err})
            return
        if self.core is None and path != "/joy":
            self._json(503, {"ok": False, "msg": "core unavailable"})
            return
        if path == "/joy":
            axes, buttons, jerr = _parse_joy_body(body)
            if jerr:
                self._json(400, {"ok": False, "msg": jerr})
                return
            if self.joy is None:
                self._json(503, {"ok": False, "msg": "joy unavailable"})
                return
            ok, msg = self.joy.update(axes, buttons)
            self._json(200 if ok else 503, {"ok": ok, "msg": msg})
            return
        if path == "/mode":
            mode = str(body.get("mode") or "")
            if not any(m["mode"] == mode for m in MODE_DEFS):
                self._json(400, {"ok": False, "msg": "未知模式: {}".format(mode)})
                return
            ok, msg = self.core.modes.request("mode", mode)
            self._json(200 if ok else 409, {"ok": ok, "msg": msg})
            return
        if path == "/mode_sim":
            if "delay" in body:
                ok, msg = self.core.sim_modes.set_delay(body.get("delay"))
                code = 200 if ok else 400
            else:
                ok, msg = self.core.sim_modes.set_enabled(bool(body.get("on")))
                code = 200 if ok else 409
            self._json(code, {"ok": ok, "msg": msg})
            return
        if path == "/gripper":
            action = str(body.get("action") or "")
            if action not in ("open", "clamp"):
                self._json(400, {"ok": False, "msg": "action 须为 open/clamp"})
                return
            ok, msg = self.core.modes.request("gripper", action)
            self._json(200 if ok else 409, {"ok": ok, "msg": msg})
            return
        if path == "/sim":
            toggle = body.get("toggle")
            once = body.get("once")
            if toggle:
                ok, msg = self.core.sim.toggle(str(toggle))
            elif once:
                ok, msg = self.core.sim.once(str(once))
            else:
                ok, msg = False, "需要 toggle 或 once 字段"
            self._json(200 if ok else 400, {"ok": ok, "msg": msg})
            return
        if path == "/lora_tx":
            ok, msg = self.core.lora.send_cmd(str(body.get("op") or ""))
            self._json(200 if ok else 400, {"ok": ok, "msg": msg})
            return
        if path == "/lora_cfg":
            if "mode" in body:
                ok, msg = self.core.lora.set_mode(str(body["mode"]))
            elif "spawn" in body:
                ok, msg = self.core.lora.spawn_lora_node(bool(body["spawn"]))
            else:
                ok, msg = False, "需要 mode 或 spawn 字段"
            self._json(200 if ok else 400, {"ok": ok, "msg": msg})
            return
        if path == "/remote_auto":
            ok, msg = self.core.auto.set_auto(not self.core.auto.auto_on)
            self._json(200, {"ok": ok, "msg": msg})
            return
        if path == "/camera_cfg":
            if Handler.camera is None:
                self._json(503, {"ok": False, "msg": "camera unavailable"})
                return
            ok, msg, code = Handler.camera.configure(
                source=body.get("source"), fps=body.get("fps"),
                quality=body.get("quality"))
            self._json(code, {"ok": ok, "msg": msg})
            return

    def log_message(self, *args):   # 静默访问日志
        pass


# ---------------------------------------------------------------------------
# ROS 接线
# ---------------------------------------------------------------------------
def run():
    import rospy
    from std_msgs.msg import String
    from grasp_hexapod_msgs.msg import BtStateArray, RemoteCmd
    from bt_monitor import snapshot_from_msg

    rospy.init_node("bt_dashboard", anonymous=True)
    port = int(rospy.get_param("~port", 8080))
    host = rospy.get_param("~host", "0.0.0.0")
    lora_mode = rospy.get_param("~lora_mode", "pty")

    core = DashboardCore()
    core.sysmon.start()                # 资源监测 1s 采样（/sys.json）

    def _sim_mode_factory(handler):
        from grasp_hexapod_msgs.srv import SwitchMode, SwitchModeResponse

        def _handler(req):
            ok, msg = handler(req)
            return SwitchModeResponse(success=ok, message=msg)

        return rospy.Service(SWITCH_MODE_SERVICE, SwitchMode, _handler)

    core.sim_modes._factory = _sim_mode_factory
    core.sim_modes.delay_s = max(
        0.0, float(rospy.get_param("~sim_mode_delay", 5.0)))

    # LoRa 话题直发发布器（懒建）
    def _lora_topic_publish(body):
        pub = getattr(core, "_lora_cmd_pub", None)
        if pub is None:
            pub = core._lora_cmd_pub = rospy.Publisher(
                LORA_COMMAND_TOPIC, String, queue_size=5)
        deadline = time.time() + 0.6
        while pub.get_num_connections() == 0 and time.time() < deadline:
            time.sleep(0.05)
        pub.publish(String(data=body))
        return pub.get_num_connections() > 0

    core.lora._topic_publish = _lora_topic_publish

    from sensor_msgs.msg import Joy as JoyMsg
    joy_pub = rospy.Publisher(JOY_TOPIC, JoyMsg, queue_size=10)
    Handler.core = core
    Handler.joy = JoyLink(joy_pub, log=rospy.loginfo)
    Handler.camera = CameraFeed(
        color_topic=rospy.get_param("~camera_topic",
                                    "/camera/color/image_raw"),
        tag_topic=rospy.get_param("~tag_image_topic",
                                  "/xiaolan/tag_detections_image"),
        fps=float(rospy.get_param("~camera_fps", 8.0)),
        quality=rospy.get_param("~camera_quality", "raw"),
        log=rospy.loginfo)

    def on_bt_state(msg):
        core.bt.update(snapshot_from_msg(msg))
        core.auto.on_phase(msg.active_phase)

    def on_lora_status(msg):       # STA 上行：话题直发模式经此回传；
        if core.lora.mode == "topic":   # PTY 模式由串口侧解码，勿重复计
            core.lora.handle_body(msg.data, via="话题")
            core.auto.on_sta()

    def on_remote_cmd(msg):
        core.on_remote_cmd(msg.mode)

    rospy.Subscriber(BT_STATE_TOPIC, BtStateArray, on_bt_state, queue_size=10)
    rospy.Subscriber(LORA_STATUS_TOPIC, String, on_lora_status, queue_size=5)
    rospy.Subscriber(REMOTE_CMD_TOPIC, RemoteCmd, on_remote_cmd, queue_size=5)
    rospy.Timer(rospy.Duration(0.5), lambda _e: Handler.joy.watchdog())
    rospy.Timer(rospy.Duration(1.0),
                lambda _e: Handler.camera.check_source())

    if lora_mode in ("pty", "topic"):
        core.lora.set_mode(lora_mode)

    # 后台循环：模拟注入周期发布（2Hz）+ 自动放行 tick（10Hz）
    stop = threading.Event()

    def _loop_sim():
        while not stop.wait(0.5):
            try:
                core.sim.tick()
            except Exception:  # noqa: BLE001
                pass

    def _loop_auto():
        while not stop.wait(0.1):
            try:
                core.auto.tick()
            except Exception:  # noqa: BLE001
                pass

    threading.Thread(target=_loop_sim, daemon=True, name="sim-tick").start()
    threading.Thread(target=_loop_auto, daemon=True, name="auto-tick").start()

    try:
        httpd = ThreadingHTTPServer((host, port), Handler)
    except OSError as exc:
        rospy.logfatal("无法监听 %s:%d（%s）。多为残留旧看板进程占用："
                       "ps aux | grep bt_dashboard 找到后 kill，或 "
                       "rosrun grasp_hexapod_bt bt_dashboard.py _port:=9000 换端口",
                       host, port, exc)
        sys.exit(1)
    pty_path = core.lora.transport.path if core.lora.transport else "未开启"
    rospy.loginfo("bt_dashboard v2 就绪：http://%s:%d （/remote 直达远端控制台）"
                  "；LoRa 链路=%s（虚拟串口 %s，rosrun lora lora_node.py "
                  "_port:=%s）；模拟注入/模式控制自持，无 sim_manual 依赖",
                  _lan_ip(), port, core.lora.mode, pty_path, pty_path)
    import signal
    rospy.on_shutdown(lambda: (stop.set(), core.sysmon.stop(),
                               core.lora.shutdown(), threading.Thread(
        target=httpd.shutdown, daemon=True).start()))
    signal.signal(signal.SIGTERM,
                  lambda *_a: rospy.signal_shutdown("sigterm"))
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        core.sysmon.stop()
        core.lora.shutdown()
        httpd.server_close()
        rospy.signal_shutdown("bt_dashboard exit")


def _lan_ip():
    import socket
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect(("8.8.8.8", 80))
        ip = sock.getsockname()[0]
        sock.close()
        return ip
    except Exception:  # noqa: BLE001
        return "0.0.0.0"


# ---------------------------------------------------------------------------
# 离线自检
# ---------------------------------------------------------------------------
def _wait_until(cond, timeout=3.0, step=0.05):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if cond():
            return True
        time.sleep(step)
    return cond()


def selftest():
    """离线：codec/模板/映射/状态机/PTY 回环/HTTP 往返（不依赖 ROS master）。"""
    import urllib.request

    # 1. LoRaCodec：与 lora_node 同款协议（"ABC"→C6），组帧/解帧/坏帧丢弃
    assert LoRaCodec.checksum(b"ABC") == "C6"
    codec = LoRaCodec()
    frame = LoRaCodec.build_frame("CMD,HEX,DEPLOY,NOW")
    body = "CMD,HEX,DEPLOY,NOW"
    assert frame == ("{}*{}\r\n".format(body, LoRaCodec.checksum(
        body.encode())).encode())
    # 分片喂入仍可解出
    assert codec.feed(frame[:5]) == []
    assert codec.feed(frame[5:]) == [body]
    bad = LoRaCodec()
    bad.feed(b"HELLO*FF\r\n")            # 校验错 → 丢弃
    assert bad.dropped == 1 and bad.lines == 1
    print("[OK] LoRaCodec 组帧/分片解帧/坏帧丢弃")

    # 2. 静态完整树模板：两棵树、深度单调、主链节点数与兜底副本一致
    templates = load_tree_templates()
    assert set(templates) == {"主链", "遥控测试链"}
    for name, tp in templates.items():
        nodes = tp["nodes"]
        assert nodes[0]["depth"] == 0
        for prev, cur in zip(nodes, nodes[1:]):
            assert cur["depth"] <= prev["depth"] + 1, (name, cur["name"])
    fb = json.loads(FALLBACK_TEMPLATES_JSON)
    assert len(templates["主链"]["nodes"]) == len(fb["主链"]["nodes"])
    assert len(templates["遥控测试链"]["nodes"]) == len(fb["遥控测试链"]["nodes"])
    assert [n["name"] for n in templates["主链"]["nodes"]] == \
           [n["name"] for n in fb["主链"]["nodes"]]
    print("[OK] 树模板（主链 %d 节点 / 遥控测试链 %d 节点，兜底副本一致）" % (
        len(templates["主链"]["nodes"]), len(templates["遥控测试链"]["nodes"])))

    # 3. 放行/建议映射
    ch, val, _ = resolve_pass("WaitDeployment")
    assert (ch, val) == ("lora", "DEPLOY")
    assert resolve_pass("IsLandingConfirmed")[:2] == ("sim", "landed")
    assert resolve_pass("WaitRtkPrecise")[:2] == ("sim", "rtk_good")
    assert resolve_pass("WaitWinchHoisted")[:2] == ("lora", "HOIST_DONE")
    assert resolve_pass("WaitHomeCmd")[:2] == ("lora", "HOME")
    assert resolve_pass("WaitTaskCommand")[0] is None       # 任务由用户起
    assert resolve_pass("执行 home")[0] is None             # 模式执行等待
    assert resolve_pass("")[0] is None
    assert suggest_for_phase("WaitDeployment")["ops"] == ["DEPLOY"]
    assert suggest_for_phase("WaitTaskCommand")["ops"] == ["RECOVER", "RELEASE"]
    assert suggest_for_phase("IsLandingConfirmed")["ops"] == []
    assert suggest_for_phase("执行 xxx") is not None
    assert suggest_for_phase("") is None
    print("[OK] 放行/建议映射")

    # 3c. SimModeService：固定延迟完成（不立刻成功）/ 抢占 / 运行中改延迟 / 关闭
    class _FakeSvcHandle:
        def shutdown(self, reason=""):
            pass

    class _Req:
        def __init__(self, m):
            self.target_mode = m

    clock4 = [1000.0]
    sms = SimModeService(log=LogBuf(), now=lambda: clock4[0], delay_s=5.0,
                         service_factory=lambda h: _FakeSvcHandle())
    ok, _ = sms.set_enabled(True)
    assert ok and sms.view()["on"] is True
    ok, msg = sms.set_enabled(True)
    assert ok and "已是" in msg                   # 重复开启幂等
    res = {}

    def _call(mode, store):
        store[mode] = sms._on_switch(_Req(mode))

    # 1) 固定延迟：home 请求后 5s 才返回（绝不立刻完成）
    th1 = threading.Thread(target=_call, args=("home", res))
    th1.start()
    time.sleep(0.15)
    assert sms.view()["current"]["mode"] == "home"   # 执行中
    clock4[0] = 1003.0
    time.sleep(0.1)
    assert res.get("home") is None                   # 5s 未到，仍阻塞
    clock4[0] = 1005.5
    assert _wait_until(lambda: res.get("home") is not None, timeout=2.0)
    assert res["home"][0] is True and "home" in res["home"][1]

    # 2) 抢占：climb 执行中被 home 抢占，按失败返回
    res2 = {}
    th2 = threading.Thread(target=_call, args=("climb", res2))
    th2.start()
    time.sleep(0.15)
    assert sms.view()["current"]["mode"] == "climb"
    res3 = {}
    th3 = threading.Thread(target=_call, args=("home", res3))
    th3.start()
    time.sleep(0.15)
    th2.join(2.0)
    assert res2["climb"][0] is False and "抢占" in res2["climb"][1]
    clock4[0] = 1011.0                               # home(1005.5+5) 到点
    assert _wait_until(lambda: res3.get("home") is not None and
                       res3["home"][0] is True, timeout=2.0)

    # 3) 运行中改延迟：新请求按新延迟完成
    ok, _ = sms.set_delay(1.0)
    assert ok and sms.view()["delay_s"] == 1.0
    res4 = {}
    th4 = threading.Thread(target=_call, args=("dock", res4))
    th4.start()
    time.sleep(0.15)
    clock4[0] += 0.5
    time.sleep(0.1)
    assert res4.get("dock") is None                  # 1s 未到
    clock4[0] += 1.0
    assert _wait_until(lambda: res4.get("dock") is not None, timeout=2.0)
    assert res4["dock"][0] is True
    ok, _ = sms.set_enabled(False)
    assert ok and sms.view()["on"] is False
    assert sms.view()["current"] is None
    print("[OK] SimModeService 固定延迟完成/抢占/运行中改延迟/关闭")

    # 4. AutoPilot：反馈->2s 倒计时->执行；每回合一次；阶段变化取消/重臂
    clock = [0.0]
    executed = []

    def fake_exec(channel, value):
        executed.append((channel, value))
        return True, "已发送 {}".format(value)

    ap = AutoPilot(executor=fake_exec, log=LogBuf(),
                   now=lambda: clock[0], delay_s=2.0)
    ap.set_auto(True)
    assert ap.pending is None or ap.pending["phase"] == ""   # 无数据不臂
    ap.pending = None
    ap.on_phase("WaitDeployment")          # 反馈 -> 2s 后发 DEPLOY
    assert ap.pending is not None and ap.pending["fire_at"] == 2.0
    clock[0] = 1.0
    ap.tick()
    assert executed == []                  # 未到点
    clock[0] = 2.0
    ap.tick()
    assert executed == [("lora", "DEPLOY")]
    ap.on_sta()                            # 已发过（本回合）-> 不重臂
    assert ap.pending is None
    ap.on_phase("IsLandingConfirmed")      # 传感器步骤 -> sim 通道
    clock[0] = 4.0
    ap.tick()
    assert ("sim", "landed") in executed
    ap.on_phase("执行 回到初始姿态")       # 模式执行 -> 无 pending
    assert ap.pending is None
    ap.on_phase("WaitHomeCmd")             # clock=4.0 -> fire_at=6.0
    clock[0] = 5.9
    ap.tick()
    assert ("lora", "HOME") not in executed   # 未到点（差 0.1s）
    clock[0] = 8.0
    ap.tick()
    assert ("lora", "HOME") in executed
    ap.set_auto(False)
    ap.on_phase("WaitDeployment")
    assert ap.pending is None              # 关自动不臂
    print("[OK] AutoPilot 反馈->2s->自动放行（每回合一次/阶段切换/开关）")

    # 5. LoraLink + 假串口：TX 组帧写入、RX 解码、STA 历史
    fake = FakeTransport()
    link = LoraLink(log=LogBuf(), transport_factory=lambda: fake)
    ok, msg = link.set_mode("pty")
    assert ok and "PTY" in msg
    ok, _ = link.send_cmd("DEPLOY")
    assert ok and fake.written and fake.written[-1] == LoRaCodec.build_frame(
        "CMD,HEX,DEPLOY,NOW")
    fake.to_read.extend(LoRaCodec.build_frame("STA,HEX,LANDED,1.00,2.00"))
    assert _wait_until(lambda: link.view()["rx"] == 1)
    view = link.view()
    assert view["sta"] and view["sta"][-1]["status"] == "LANDED"
    assert view["tx"] == 1 and view["mode"] == "pty"
    ok, _ = link.send_cmd("HOME")
    assert ok and view["tx"] + 1 == link.view()["tx"]
    link.set_mode("off")
    ok, msg = link.send_cmd("HOME")
    assert not ok and "未开启" in msg
    print("[OK] LoraLink 假串口 TX/RX/STA/模式切换")

    # 5b. 真实 PTY 回环：模拟 lora_node 打开 slave 收发（含 raw 无回显）
    real = LoraLink(log=LogBuf())
    ok, _ = real.set_mode("pty")
    assert ok
    path = real.transport.path
    peer = os.open(path, os.O_RDWR | os.O_NOCTTY)     # 扮演 lora_node
    try:
        ok, _ = real.send_cmd("RECOVER")
        assert ok
        r, _, _ = select.select([peer], [], [], 2.0)
        assert r
        got = os.read(peer, 256)
        assert got == LoRaCodec.build_frame("CMD,HEX,RECOVER,NOW")
        os.write(peer, LoRaCodec.build_frame("STA,HEX,DONE,0.00,0.00"))
        assert _wait_until(lambda: real.view()["rx"] == 1)
        assert real.view()["sta"][-1]["status"] == "DONE"
        assert real.view()["rx"] == 1        # 无回显（否则会把 TX 帧当 RX）
    finally:
        os.close(peer)
        real.shutdown()
    print("[OK] 真实 PTY 虚拟串口回环（帧透传/raw 无回显/STA 解码）")

    # 6. SimInjector：开关状态流转 + 一次性动作（消息构造需工作空间消息包）
    published = []
    sim = SimInjector(publish=lambda topic, msg: published.append((topic, msg)) or True,
                      log=LogBuf())
    ok, _ = sim.toggle("sensors")
    assert ok and sim.view()["toggles"]["sensors"] is True
    sim.toggle("sensors")
    assert sim.view()["toggles"]["sensors"] is False
    try:
        from grasp_hexapod_msgs.msg import EncoderState, SensorHealthArray
        from sensor_msgs.msg import NavSatFix
        ok, _ = sim.once("landed")
        assert ok and published[-1][0] == ENCODER_TOPIC
        assert published[-1][1].landed is True and published[-1][1].angle == 135.0
        ok, _ = sim.once("rtk_good")
        assert published[-1][0] == FIX_TOPIC
        assert published[-1][1].position_covariance[0] == 0.01
        ok, _ = sim.once("sensor_bad_imu")
        assert published[-1][0] == SENSOR_HEALTH_TOPIC
        bad = [h for h in published[-1][1].sensors if h.name == "imu"]
        assert bad and bad[0].fresh is False
        ok, _ = sim.once("zzz")
        assert not ok
        print("[OK] SimInjector 开关/一次性（消息口径与 sim_manual 一致）")
    except ImportError:
        print("[SKIP] SimInjector 消息构造（无 ROS 环境消息包）")

    # 7. ModeControl：后台线程调用 + 日志
    calls = []

    def fake_caller(kind, value):
        calls.append((kind, value))
        time.sleep(0.05)
        return True, "fake ok"

    mc = ModeControl(caller=fake_caller, log=LogBuf())
    ok, _ = mc.request("mode", "climb")
    assert ok and mc.view()["busy"] is True
    ok, _ = mc.request("mode", "dock")
    assert not ok                       # 忙时拒绝
    assert _wait_until(lambda: not mc.view()["busy"])
    assert calls == [("mode", "climb")]
    assert any("climb" in e["msg"] for e in mc.view()["log"])
    print("[OK] ModeControl 异步调用/忙拒绝/日志")

    # 8. DashboardCore 载荷：结构齐全 + 版本缓存
    core = DashboardCore()
    core.lora.shutdown()
    p1 = core.payload()
    assert core.payload() is p1          # 无变化零序列化
    core.bt.update({"tree_name": "主链", "root_status": "RUNNING",
                    "mission_status": "", "active_phase": "WaitDeployment",
                    "active_feedback": "", "nodes": []})
    p2 = core.payload()
    assert p2 is not p1
    data = json.loads(p2)
    for key in ("server_now", "bt", "sim", "mode", "lora", "remote"):
        assert key in data, key
    assert data["bt"]["active_phase"] == "WaitDeployment"
    assert data["remote"]["suggest"]["ops"] == ["DEPLOY"]
    assert data["mode"]["sim_service"]["on"] is False
    assert data["mode"]["sim_service"]["delay_s"] == 5.0
    fake_tx = FakeTransport()          # 链路可发（无任务计时钩子，仅验证收发）
    core.lora._tf = lambda: fake_tx
    core.lora.set_mode("pty")
    ok, _ = core.lora.send_cmd("RECOVER")
    assert ok and fake_tx.written
    core.lora.shutdown()
    print("[OK] DashboardCore 载荷结构/版本缓存/链路发送")

    # 8b. SysMonitor 资源采样：纯 /proc+/sys 读取与差分（无 ROS 依赖）
    mon = SysMonitor(interval=0.05)
    mon.start()
    assert _wait_until(lambda: mon.view()["cpu"] is not None)
    v = mon.view()
    assert v["mem_pct"] > 0 and v["mem_total_gb"] > 0
    assert v["disk_pct"] > 0 and v["self_rss_mb"] > 0
    assert v["hist"] and v["hist"][-1]["mem"] == v["mem_pct"]
    mon.stop()
    print("[OK] SysMonitor 资源采样（CPU/内存/温度/磁盘/看板进程）")

    # 8c. CameraFeed：直通字节一致/限速/转码尺寸/raw 回退/configure/tag 守护
    class _FakeSub:
        def __init__(self):
            self.unregistered = False

        def unregister(self):
            self.unregistered = True

    class _CMsg:                       # CompressedImage 替身
        def __init__(self, data):
            self.data = data

    def make_camera(probe_fn):
        subs = []

        def subscribe(topic, cb, compressed):
            sub = _FakeSub()
            subs.append({"topic": topic, "cb": cb, "compressed": compressed,
                         "sub": sub})
            return sub

        cam = CameraFeed("/cam/image_raw", "/tag/image", fps=8.0,
                         quality="raw", log=lambda m: None,
                         subscribe=subscribe, probe=probe_fn)
        return cam, subs

    try:
        import cv2 as _cv2
        import numpy as _np
        have_cv2 = True
    except ImportError:
        have_cv2 = False

    cam, subs = make_camera(lambda t: t.endswith("/compressed"))
    cam.acquire()
    assert subs[0]["topic"] == "/cam/image_raw/compressed"
    assert subs[0]["compressed"] is True
    payload = b"\xff\xd8FAKEJPEG\xff\xd9"
    subs[0]["cb"](_CMsg(payload))
    assert cam.latest()[0] == payload             # 原画直通：字节一致
    for _ in range(5):
        subs[0]["cb"](_CMsg(payload))             # 同一瞬时多帧 → 限速
    assert cam.latest()[1] == 1
    v = cam.view()
    assert v["source"] == "color" and v["mode"] == "compressed"
    assert v["how"] == "直通" and v["viewers"] == 1
    assert cam.configure(fps=7)[0] is False       # 非法帧率
    assert cam.configure(quality="zzz")[0] is False
    ok, msg, code = cam.configure(source="tag")
    assert ok is False and code == 409 and "未运行" in msg
    cam.release()
    assert subs[-1]["sub"].unregistered

    if have_cv2:
        img8 = _np.zeros((480, 848, 3), _np.uint8)
        okj, jpg = _cv2.imencode(".jpg", img8)
        assert okj
        cam, subs = make_camera(lambda t: t.endswith("/compressed"))
        cam.acquire()
        cam.configure(quality="std")
        subs[0]["cb"](_CMsg(jpg.tobytes()))
        dec = _cv2.imdecode(
            _np.frombuffer(cam.latest()[0], _np.uint8), _cv2.IMREAD_COLOR)
        assert dec.shape[:2] == (480, 848)        # 标准：原尺寸重编码
        cam.configure(quality="smooth")
        time.sleep(0.13)                          # 越过 8fps 限速窗口
        subs[0]["cb"](_CMsg(jpg.tobytes()))
        dec = _cv2.imdecode(
            _np.frombuffer(cam.latest()[0], _np.uint8), _cv2.IMREAD_COLOR)
        assert dec.shape[:2] == (240, 424)        # 流畅：半尺寸
        cam.release()

        # raw 回退：compressed 无发布者 → 订 raw 并编码
        cam2, subs2 = make_camera(lambda t: t == "/tag/image")
        cam2.acquire()
        assert subs2[0]["topic"] == "/cam/image_raw"
        assert subs2[0]["compressed"] is False
        assert cam2.view()["how"] == "raw 编码"
        img = _np.full((60, 80, 3), 128, _np.uint8)

        class _RMsg:
            encoding = "rgb8"
            height, width, step = 60, 80, 240
            data = img.tobytes()

        subs2[0]["cb"](_RMsg())
        assert cam2.latest()[1] == 1
        dec = _cv2.imdecode(
            _np.frombuffer(cam2.latest()[0], _np.uint8), _cv2.IMREAD_COLOR)
        assert dec.shape[:2] == (60, 80)
        ok, _, _ = cam2.configure(source="tag")   # 检测器在跑 → 允许
        assert ok
        cam2.release()

    # 压缩静默回退：有发布者但 3s 无帧 → check_source 切 raw
    cam3, subs3 = make_camera(lambda t: t.endswith("/compressed"))
    cam3.acquire()
    assert subs3[0]["compressed"] is True
    cam3._first_frame_deadline = time.monotonic() - 1.0   # 伪造已超时
    cam3.check_source()
    assert subs3[-1]["topic"] == "/cam/image_raw"
    assert cam3._prefer_raw is True
    cam3.release()

    # tag 守护：查看中检测器下线 → 自动切回彩色
    probe_state = {"/cam/image_raw/compressed": True,
                   "/tag/image": True, "/tag/image/compressed": True}
    cam4, subs4 = make_camera(lambda t: probe_state.get(t, False))
    cam4.acquire()
    ok, _, _ = cam4.configure(source="tag")
    assert ok and subs4[-1]["topic"] == "/tag/image/compressed"
    cam4._first_frame_deadline = None                     # 已出帧
    del probe_state["/tag/image"]
    cam4.check_source()
    assert cam4.view()["source"] == "color"
    assert subs4[-1]["topic"] == "/cam/image_raw/compressed"
    cam4.release()
    print("[OK] CameraFeed 直通/限速/转码/raw 回退/configure/tag 守护"
          + ("" if have_cv2 else "（cv2 缺失，转码用例跳过）"))

    # 9. HTTP 往返：页面标记 + state.json + POST 各端点 + 坏请求
    try:
        from grasp_hexapod_msgs.msg import EncoderState  # noqa: F401
        have_msgs = True
    except ImportError:
        have_msgs = False
    core2 = DashboardCore()
    fake2 = FakeTransport()
    core2.lora._tf = lambda: fake2
    core2.lora.set_mode("pty")
    core2.sim._publish = lambda topic, msg: True     # 免 ROS 发布器
    core2.modes._caller = fake_caller
    Handler.core = core2
    Handler.joy = JoyLink(_FakeJoyPub(), make_msg=lambda a, b: (list(a), list(b)))
    cam_http, cam_http_subs = make_camera(lambda t: False)  # tag 不可用
    Handler.camera = cam_http
    core2.sysmon.sample()              # 一拍填充资源数据（CPU 差分需第二拍）
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        base = "http://127.0.0.1:{}".format(port)
        for path, marks in (
                ("/", ["viewBt", "sideCol", "sideA", "sideB", "mainLayout",
                       "camCard", "camBtn", "camZoom", "camOverlay", "camera.mjpg",
                       "camCtrl", "data-cam-src", "data-cam-q", "data-cam-fps",
                       "renderCamera", "camera_cfg", "eventLog", "data-logf",
                       "simBadge", "treeCard", "modeCard", "simCard",
                       "modeGrid", "data-gripper", "viewJoy",
                       "makeStick", "data-sim-toggle", "data-sim-once",
                       "data-op", "autoSw", "loraLinkCard",
                       "spawnChk", "treeWrap", "chipCpu", "chipSelf",
                       "renderSys",
                       "fetch(\"state.json\""]),
                ("/remote", ["loraLinkCard", "makeStick"])):
            page = urllib.request.urlopen(base + path, timeout=5).read().decode("utf-8")
            for mark in marks:
                assert mark in page, (path, mark)
        assert "__TEMPLATES_JSON__" not in page and "__AUTO_DELAY__" not in page

        st = json.loads(urllib.request.urlopen(base + "/state.json",
                                               timeout=5).read().decode("utf-8"))
        assert st["lora"]["mode"] == "pty" and st["remote"]["auto_on"] is False
        st2 = json.loads(urllib.request.urlopen(base + "/sys.json",
                                                timeout=5).read().decode("utf-8"))
        assert st2["sys"]["mem_pct"] > 0 and st2["sys"]["self_rss_mb"] > 0
        assert st2["sys"]["disk_pct"] > 0
        assert st2["camera"] is not None and st2["camera"]["fps_cap"] == 8.0
        Handler.camera = None
        try:   # 无 CameraFeed 时拉流端点应 503
            urllib.request.urlopen(base + "/camera.mjpg", timeout=5).read()
            raise AssertionError("无 CameraFeed 时 /camera.mjpg 应 503")
        except urllib.error.HTTPError as err:
            assert err.code == 503
        finally:
            Handler.camera = cam_http

        def _post(path_, payload):
            req = urllib.request.Request(
                base + path_, data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"}, method="POST")
            try:
                return json.loads(urllib.request.urlopen(
                    req, timeout=5).read().decode())
            except urllib.error.HTTPError as err:      # noqa: F821
                return {"__code__": err.code}

        resp = _post("/lora_tx", {"op": "DEPLOY"})
        assert resp["ok"] and fake2.written
        resp = _post("/lora_tx", {"op": "NOPE"})
        assert resp.get("__code__") == 400 and not resp.get("ok")
        resp = _post("/sim", {"toggle": "sensors"})
        assert resp["ok"] and core2.sim.view()["toggles"]["sensors"] is True
        resp = _post("/sim", {"once": "landed"})
        assert resp.get("ok") or not have_msgs   # 无 ROS 消息包时构造失败可接受
        resp = _post("/mode", {"mode": "walk"})
        assert resp["ok"]
        assert _wait_until(lambda: any("walk" in e["msg"]
                                       for e in core2.modes.view()["log"]))
        resp = _post("/mode", {"mode": "zzz"})
        assert resp.get("__code__") == 400 and not resp.get("ok")
        resp = _post("/remote_auto", {})
        assert resp["ok"] and core2.auto.view()["auto_on"] is True
        resp = _post("/mode_sim", {"on": True})
        assert resp.get("__code__") == 409 and not resp.get("ok")   # 离线无 ROS 服务工厂
        resp = _post("/mode_sim", {"on": False})
        assert resp["ok"]
        resp = _post("/lora_cfg", {"mode": "off"})
        assert resp["ok"] and core2.lora.mode == "off"
        resp = _post("/camera_cfg", {"fps": 5})
        assert resp["ok"] and cam_http._fps == 5.0
        resp = _post("/camera_cfg", {"fps": 7})
        assert resp.get("__code__") == 400 and not resp.get("ok")
        resp = _post("/camera_cfg", {"source": "tag"})
        assert resp.get("__code__") == 409 and not resp.get("ok")

        req = urllib.request.Request(
            base + "/joy", data=json.dumps(
                {"axes": [0.2, -0.8], "buttons": [0, 1, 0]}).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        resp = json.loads(urllib.request.urlopen(req, timeout=5).read().decode())
        assert resp["ok"] is True
        try:
            urllib.request.urlopen(urllib.request.Request(
                base + "/joy", data=json.dumps({"axes": "bad"}).encode("utf-8"),
                headers={"Content-Type": "application/json"}, method="POST"),
                timeout=5)
            raise AssertionError("坏手柄帧应 400")
        except urllib.error.HTTPError as err:
            assert err.code == 400
        print("[OK] HTTP 往返（页面/state.json/各 POST 端点/坏请求拒绝）")
    finally:
        httpd.shutdown()
        httpd.server_close()
        core2.lora.shutdown()
        Handler.camera = None

    # 10. JoyLink：透传/停报补零/空闲停发（沿用 v1 语义）
    joy_pub = _FakeJoyPub()
    clock2 = [100.0]
    joy = JoyLink(joy_pub, log=print, now_fn=lambda: clock2[0],
                  make_msg=lambda a, b: {"axes": list(a), "buttons": list(b)})
    ok, _ = joy.update([0.5, -0.5, 0, 0], [0, 1, 0])
    assert ok and len(joy_pub.frames) == 1
    joy.watchdog()
    assert len(joy_pub.frames) == 1
    clock2[0] += 2.0
    joy.watchdog()
    assert len(joy_pub.frames) == 2
    assert joy_pub.frames[1]["axes"] == [0.0] * JOY_AXES_LEN
    assert joy.view()["active"] is False
    print("[OK] JoyLink 帧透传/停报补零（松手）/空闲停发")

    print("selftest 全部通过")


class _FakeJoyPub:
    def __init__(self):
        self.frames = []

    def publish(self, msg):
        self.frames.append(msg)

    def get_num_connections(self):
        return 2


def main():
    parser = argparse.ArgumentParser(
        description="行为树 Web 实时看板 v2（完整树/模式控制/模拟注入/LoRa 地面站仿真）")
    parser.add_argument("--selftest", action="store_true",
                        help="离线自检（不依赖 ROS）")
    args, _ = parser.parse_known_args()
    if args.selftest:
        selftest()
        return
    run()


if __name__ == "__main__":
    main()
