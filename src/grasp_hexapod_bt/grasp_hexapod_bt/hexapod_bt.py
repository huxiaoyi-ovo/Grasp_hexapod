"""Mission and remote-control trees. The bridge owns all ROS I/O."""

import py_trees
from py_trees.common import Status


MODE_LABELS = {
    "home": "回到初始姿态(含复位)",
    "walk": "行走",
    "climb": "攀爬到小蓝上 ㉘",
    "dock": "对接夹紧 ㉙㉚（八环导引+抬腿+夹爪clamp+确认）",
    "spin_search": "自转搜索小蓝 ㉖",
    "release": "释放小蓝 ⑪（夹爪open）",
    "approach": "接近导航到攀爬点 ㉗（RTK粗导航+tag精导航）",
}


class BridgeContext:
    def __init__(self):
        self.status_log = []
        self.mission_mode = None

    def report_status(self, status, dt=0.):
        self.status_log.append(status)


class Timeout(py_trees.decorators.Decorator):
    """Count only ticks reaching the child. A paused ancestor freezes this budget."""

    def __init__(self, name, child, duration):
        super().__init__(name=name, child=child)
        self.duration = duration

    def initialise(self):
        self.elapsed = 0.

    def update(self):
        if self.decorated.status != Status.RUNNING:
            self.feedback_message = ""
            return self.decorated.status
        self.elapsed += self.dt
        if self.elapsed > self.duration:
            self.feedback_message = self.name
            return Status.FAILURE
        return Status.RUNNING


class SafetyGate(py_trees.composites.Composite):
    """Recheck a guard each tick. RUNNING suspends the task without invalidating it."""

    def __init__(self, name, guard, task):
        super().__init__(name=name, children=[guard, task])

    def tick(self):
        guard, task = self.children
        self.current_child = guard
        yield from guard.tick()
        if guard.status == Status.SUCCESS:
            self.current_child = task
            yield from task.tick()
        elif guard.status == Status.FAILURE and task.status == Status.RUNNING:
            task.stop(Status.INVALID)
        self.status = self.current_child.status
        if self.status != Status.RUNNING:
            self.stop(self.status)
        yield self


class IsSensorDataOk(py_trees.behaviour.Behaviour):
    """统一传感器数据自检（每 tick）：任一传感器不 fresh 即 hold_motion
    停走并 RUNNING 暂停主流程（暂停非中止），恢复后继续；连续异常时长
    由外层 Timeout 限定，超时 FAILURE 走失败回退。"""

    def __init__(self, ctx, name="IsSensorDataOk"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        report = self.ctx.sensor_health()
        bad = [
            "{}({})".format(name, entry.get("reason") or "数据异常")
            for name, entry in report.items()
            if not entry.get("online") or not entry.get("fresh")
        ]
        if not report:
            bad.append("无健康报告")
        if bad:
            self.ctx.hold_motion("sensor_not_fresh")
            self.feedback_message = ("传感器异常: " + ",".join(sorted(bad))
                                     + "，停走等待恢复")
            return Status.RUNNING
        self.feedback_message = "传感器数据全部正常"
        return Status.SUCCESS


class WaitSensorsReady(py_trees.behaviour.Behaviour):
    """传感器上线门禁（SafetyInit 一次性启动检查）：全部 online 才放行。"""

    def __init__(self, ctx, name="WaitSensorsReady"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        report = self.ctx.sensor_health()
        offline = [name for name, entry in report.items() if not entry.get("online", False)]
        if not report or offline:
            self.feedback_message = "等待传感器上线: " + ",".join(sorted(offline))
            return Status.RUNNING
        self.feedback_message = "传感器链路全部在线"
        return Status.SUCCESS


class WaitTaskCommand(py_trees.behaviour.Behaviour):
    """⑤/⑲ 等待任务命令：写入 ctx.mission_mode 后放行。"""

    def __init__(self, ctx, name="WaitTaskCommand"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        cmd = self.ctx.receive_task_command()
        if cmd is None:
            self.feedback_message = "等待地面任务命令（⑤/⑲）"
            return Status.RUNNING
        if cmd in ("release", "recover"):
            self.ctx.mission_mode = cmd
            self.feedback_message = "收到任务命令: {}".format(cmd)
            return Status.SUCCESS
        self.feedback_message = "非法任务命令: {}".format(cmd)
        return Status.FAILURE


class CheckMissionMode(py_trees.behaviour.Behaviour):
    """任务模式分流条件：ctx.mission_mode == mode。"""

    def __init__(self, ctx, mode, name=None):
        super().__init__(name or "CheckMissionMode_{}".format(mode))
        self.ctx = ctx
        self.mode = mode

    def update(self):
        return Status.SUCCESS if self.ctx.mission_mode == self.mode else Status.FAILURE


class CheckRemoteCmd(py_trees.behaviour.Behaviour):
    """遥控测试链：当前遥控命令 == mode 时才放行（主链不使用）。"""

    def __init__(self, ctx, mode, name=None):
        super().__init__(name or "CheckRemoteCmd_{}".format(mode))
        self.ctx = ctx
        self.mode = mode

    def update(self):
        cmd = self.ctx.read_remote_cmd()
        if cmd and cmd.get("mode") == self.mode:
            self.feedback_message = "遥控选择: {}".format(self.mode)
            return Status.SUCCESS
        return Status.FAILURE


class WaitRtkPrecise(py_trees.behaviour.Behaviour):
    """RTK 协方差监护：超限 → hold_motion 停走（RUNNING，暂停非中止）。"""

    def __init__(self, ctx, name="WaitRtkPrecise"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        if self.ctx.rtk_covariance_ok():
            self.feedback_message = "RTK 协方差达标"
            return Status.SUCCESS
        self.ctx.hold_motion("rtk_covariance")
        self.feedback_message = "RTK 协方差超限，停走等待恢复"
        return Status.RUNNING


class IsAbortRequested(py_trees.behaviour.Behaviour):
    """二级打断监护（每 tick，主流程最高优先级）：abort 事件置位 → FAILURE，
    整树走失败回退（保持 HOLD + 上报 FAILED），任务终止。

    事件源：LoRa CMD,HEX,ABORT、遥控 B 键（reset_edge 上升沿）。锁存读后清；
    失败回退分支自身不再被本节点拦截（guard 只在主流程内）。
    """

    def __init__(self, ctx, name="IsAbortRequested"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        if self.ctx.poll_abort_command():
            self.feedback_message = "收到打断命令（ABORT/B键），任务终止"
            return Status.FAILURE
        self.feedback_message = ""
        return Status.SUCCESS


class PauseGate(py_trees.decorators.Decorator):
    """一级暂停门（可恢复）：paused → 自身 RUNNING 且**不 tick 孩子**，
    孩子子树的状态与 memory 位置保留（暂停非中止），恢复后从原阶段继续，
    RunMode watchdog 计时同步冻结；未暂停 → 透传孩子状态。

    必须重写 tick() 而非只用 update()：Decorator.tick 默认先 tick 孩子，
    暂停期间不能触碰孩子——否则外层 memory=False Sequence 会把任务序列
    推进/失效（恢复后从头重跑，重复上报状态）。
    """

    def __init__(self, ctx, child, name="PauseGate"):
        super().__init__(name=name, child=child)
        self.ctx = ctx

    def tick(self):
        if self.ctx.is_paused():
            if self.status != Status.RUNNING:
                self.initialise()
            self.ctx.hold_motion("paused")
            self.feedback_message = "任务暂停中（PAUSE），停走等待 RESUME"
            self.status = Status.RUNNING
            yield self
            return
        self.feedback_message = ""
        for node in super().tick():
            yield node

    def update(self):
        # 仅未暂停路径（super().tick()）到达：孩子本 tick 已 tick，透传状态
        return self.decorated.status


class RunMode(py_trees.behaviour.Behaviour):
    """执行一个模式：调 ctx.switch_mode（统一 switch_mode 服务）。

    该服务自动执行模式的完整连续性流程（如 dock 内含 tag导引+抬腿+夹爪
    clamp+结束确认），响应即最终结果。桥接把阻塞式服务包装为三态：
    RUNNING→RUNNING、SUCCESS→SUCCESS、FAILED→FAILURE（问题进 feedback）。
    切换幂等由桥接保证，反应式父级复检不会重复触发。

    内置单模式执行 watchdog：RUNNING 累计时长超过 ctx.mode_timeout(mode)
    （暂停/传感器停走期间本节点不被 tick，计时自然冻结）→ FAILURE 走失败
    回退；终态返回优先于超时判断。None=不限时（连续模式如 walk）。
    """

    def __init__(self, ctx, mode, name=None):
        super().__init__(name or "RunMode_{}".format(mode))
        self.ctx = ctx
        self.mode = mode
        self.elapsed_s = 0.0

    def initialise(self):
        # 每次从非 RUNNING 进入执行（含失败回退重入）时重新计时。
        self.elapsed_s = 0.0

    def update(self):
        state, message = self.ctx.switch_mode(self.mode)
        if state == "SUCCESS":
            self.feedback_message = "模式 {} 完成".format(self.mode)
            return Status.SUCCESS
        if state == "FAILED":
            self.feedback_message = "模式 {} 失败: {}".format(self.mode, message)
            return Status.FAILURE
        timeout = self.ctx.mode_timeout(self.mode)
        if timeout is not None:
            self.elapsed_s += self.dt
            if self.elapsed_s > timeout:
                self.feedback_message = "模式 {} 执行超时(>{:.0f}s)，按异常打断".format(
                    self.mode, timeout)
                return Status.FAILURE
        self.feedback_message = message or "模式 {} 执行中".format(self.mode)
        return Status.RUNNING


class WaitDeployment(py_trees.behaviour.Behaviour):
    """⑨ 等待绞盘下放·六足下降开始。"""

    def __init__(self, ctx, name="WaitDeployment"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        return _action_status(self.ctx.wait_deployment(self.dt))


class IsLandingConfirmed(py_trees.behaviour.Behaviour):
    """⑩/㉔ 编码器落地判断（topic 持续反馈两态）。"""

    def __init__(self, ctx, name="IsLandingConfirmed"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        if self.ctx.is_landing_confirmed():
            self.feedback_message = "编码器确认落地"
            return Status.SUCCESS
        self.feedback_message = "未落地，继续等待"
        return Status.RUNNING


class ReportStatus(py_trees.behaviour.Behaviour):
    def __init__(self, ctx, status, name="ReportStatus"):
        super().__init__(name)
        self.ctx = ctx
        # 不能用 self.status（与 py_trees Behaviour.status 冲突）。
        self.report_value = status

    def update(self):
        self.ctx.report_status(self.report_value, self.dt)
        return Status.SUCCESS


class WaitWinchHoisted(py_trees.behaviour.Behaviour):
    def __init__(self, ctx, name="WaitWinchHoisted"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        return _action_status(self.ctx.wait_winch_hoisted(self.dt))


class WaitHomeCmd(py_trees.behaviour.Behaviour):
    """等待地面「恢复初始」命令（订阅 /lora/command CMD,HEX,HOME,…）。"""

    def __init__(self, ctx, name="WaitHomeCmd"):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        return _action_status(self.ctx.wait_home_cmd(self.dt))


# --------------------------------------------------------------------------
# 树构建
# --------------------------------------------------------------------------
def _action_status(result):
    """True=完成(SUCCESS)；False=进行中(RUNNING)；None=失败(FAILURE)。"""
    if result is None:
        return Status.FAILURE
    return Status.SUCCESS if result else Status.RUNNING


def _run_mode(ctx, mode):
    """单模式执行：一个 RunMode 节点（一模式一节点）。"""
    label = MODE_LABELS.get(mode, mode)
    return RunMode(ctx, mode, name="执行 {}".format(label))


def build_release_subtree(ctx):
    """释放分支子树（⑤ 任务）：release 模式内部完成（含夹爪 open）。

    结构（对应 Groot XML BehaviorTree ReleaseMissionSubtree）：
      释放分支_释放小蓝（Sequence memory=True）
      ├─ IsReleaseMission
      ├─ RunMode(release) → RELEASED
      ├─ 拉升⑫ → WaitHomeCmd → RunMode(home) → RESET_DONE
    """
    return py_trees.composites.Sequence(
        name="释放分支_释放小蓝", memory=True, children=[
            CheckMissionMode(ctx, "release", name="IsReleaseMission"),
            _run_mode(ctx, "release"),
            ReportStatus(ctx, status="RELEASED"),
            WaitWinchHoisted(ctx),
            WaitHomeCmd(ctx),                          # 等地面恢复初始命令
            _run_mode(ctx, "home"),                    # 恢复初始姿态
            ReportStatus(ctx, status="RESET_DONE"),    # 归位完成回传
        ])


def build_recover_subtree(ctx, rtk_wait_timeout_s=60.0):
    """回收分支子树（⑲ 任务）：接近导航 → climb → home → dock → 收尾。

    结构（对应 Groot XML BehaviorTree RecoverMissionSubtree）：
      回收分支_抓取回收（Sequence memory=True）
      ├─ IsRecoveryMission → LANDED
      ├─ 定位导航_带RTK精度监视（spin_search → approach，RTK 协方差监护；
      │   approach 内部含 RTK 粗导航 + 视觉 tag 伺服到攀爬起点）
      └─ RunMode(climb) → RunMode(home，含松开夹爪+归位) → RunMode(dock)
          → CLAMPED → 拉升㉜ → WaitHomeCmd → RunMode(home) → RESET_DONE
    """
    locate_and_nav = SafetyGate(
        name="定位导航_带RTK精度监视",
        guard=Timeout(name="RTK精度等待超时", child=WaitRtkPrecise(ctx),
                      duration=rtk_wait_timeout_s),
        task=py_trees.composites.Sequence(
            name="定位导航步骤", memory=True, children=[
                _run_mode(ctx, "spin_search"),
                _run_mode(ctx, "approach"),
            ]))

    return py_trees.composites.Sequence(
        name="回收分支_抓取回收", memory=True, children=[
            CheckMissionMode(ctx, "recover", name="IsRecoveryMission"),
            ReportStatus(ctx, status="LANDED"),        # ㉕ 落地状态回传
            locate_and_nav,                            # ㉖㉗ 搜索/接近导航
            _run_mode(ctx, "climb"),                   # ㉘ 攀爬(含姿态准备)
            _run_mode(ctx, "home"),                    # 攀爬后归位(home含松开夹爪)
            _run_mode(ctx, "dock"),                    # ㉙㉚ 对接(导引+抬腿+夹爪)
            ReportStatus(ctx, status="CLAMPED"),       # ㉛ 回传夹紧完成
            WaitWinchHoisted(ctx),                     # ㉜ 拉升绞盘回收
            WaitHomeCmd(ctx),                          # 等地面恢复初始命令
            _run_mode(ctx, "home"),                    # 恢复初始姿态
            ReportStatus(ctx, status="RESET_DONE"),    # 归位完成回传
        ])


def build_hexapod_tree(ctx, deploy_timeout_s=120.0, landing_timeout_s=120.0,
                       comms_timeout_s=10.0, rtk_wait_timeout_s=60.0,
                       sensor_fresh_timeout_s=10.0):
    # ---- SafetyInit：传感器上线 -> home 回到初始姿态(含复位) ----
    safety_init = py_trees.composites.Sequence(
        name="SafetyInit 安全初始化", memory=True, children=[
            Timeout(
                name="传感器上线超时",
                child=WaitSensorsReady(ctx),
                duration=comms_timeout_s,
            ),
            _run_mode(ctx, "home"),
        ])

    # ---- DeployAndLand：⑨ 绞盘下放 -> ⑩/㉔ 落地确认 ----
    deploy_and_land = py_trees.composites.Sequence(
        name="DeployAndLand 下放落地", memory=True, children=[
            Timeout(
                name="下放等待超时",
                child=WaitDeployment(ctx),
                duration=deploy_timeout_s,
            ),
            Timeout(
                name="落地超时",
                child=IsLandingConfirmed(ctx),
                duration=landing_timeout_s,
            ),
        ])

    # ---- 释放/回收分流（两棵任务子树，构建函数见下） ----
    mission_branch = py_trees.composites.Selector(
        name="释放或回收分流", memory=False, children=[
            build_release_subtree(ctx),
            build_recover_subtree(ctx),
        ])

    stages = py_trees.composites.Sequence(
        name="任务阶段序列", memory=True, children=[
            safety_init, deploy_and_land, mission_branch, ReportStatus(ctx, status="DONE"),
        ])
    guarded = SafetyGate(
        name="传感器监护",
        guard=Timeout(name="传感器恢复超时", child=IsSensorDataOk(ctx),
                      duration=sensor_fresh_timeout_s),
        task=stages)
    # Never emit a hold or FAILED simply because an idle tree lacks sensors.
    task = py_trees.composites.Sequence(
        name="任务接收", memory=True, children=[WaitTaskCommand(ctx), guarded])
    mission_flow = py_trees.composites.Sequence(
        name="主流程_带安全监视", memory=False, children=[
            IsAbortRequested(ctx, name="紧急打断监护_每tick"),
            PauseGate(ctx, child=task, name="任务暂停监护_可恢复"),
        ])
    root = py_trees.composites.Selector(
        name="任务失败回退", memory=False, children=[
            mission_flow, ReportStatus(ctx, status="FAILED", name="终止动作并上报失败"),
        ])
    root.context = ctx
    return root


REMOTE_MODES = ("home", "walk", "climb", "dock", "spin_search", "release")


def build_remote_test_tree(ctx):
    """遥控独立测试链：每个功能可直接切换（RunMode），不必走完整流程。

    主链不包含本树。walk 为连续模式（RunMode 保持 RUNNING 直到遥控切走）；
    其余为一次性模式。空闲（未选中任何功能）时落在末尾 idle 待命节点。
    """
    children = []
    for mode in REMOTE_MODES:
        children.append(py_trees.composites.Sequence(
            name="测试模式_{}".format(mode), memory=False, children=[
                CheckRemoteCmd(ctx, mode, name="遥控选择{}".format(mode)),
                _run_mode(ctx, mode),
            ]))
    children.append(CheckRemoteCmd(ctx, "idle", name="空闲待命"))
    select = py_trees.composites.Selector(
        name="遥控器模式选择", memory=False, children=children)
    guarded = SafetyGate(
        name="遥控传感器监护",
        guard=Timeout("传感器恢复超时", IsSensorDataOk(ctx), 10.), task=select)
    root = py_trees.composites.Sequence(
        name="遥控器测试链", memory=False, children=[
            IsAbortRequested(ctx), PauseGate(ctx, child=guarded)])
    root.context = ctx
    return root


def tick(tree, dt):
    for node in tree.iterate():
        node.dt = dt
    tree.tick_once()
    return tree.status


STATUS_SYMBOLS = {"RUNNING": "\u25cf", "SUCCESS": "\u2713",
                  "FAILURE": "\u2717", "INVALID": "\u00b7"}
STATUS_COLORS = {"RUNNING": "\033[34m", "SUCCESS": "\033[32m",
                 "FAILURE": "\033[31m", "INVALID": "\033[90m"}
_COLOR_RESET = "\033[0m"


def snapshot_tree(tree, mission_status="", tree_name=None):
    """前序快照整棵树节点状态为纯数据结构（不 import ROS）。

    读取每个节点的 name/status/feedback_message/children 并自算 depth
    （py_trees Behaviour 无内置 depth）；active_phase = 最深 RUNNING 节点
    （即“当前运行阶段”，与运行器打印的 tip 同义）。

    返回 dict：{tree_name, root_status, mission_status, active_phase,
    active_feedback, nodes:[{name,status,feedback,depth,is_leaf}]}。
    注意：主链根为失败回退 Selector，任务失败后 root_status 仍为 SUCCESS，
    因此 mission_status（调用方从 ctx.status_log 末值传入）才是任务结果。
    """
    nodes = []

    def walk(node, depth):
        nodes.append({
            "name": node.name,
            "status": node.status.name,
            "feedback": node.feedback_message or "",
            "depth": depth,
            "is_leaf": not node.children,
        })
        for child in node.children:
            walk(child, depth + 1)

    walk(tree, 0)
    running = [n for n in nodes if n["status"] == "RUNNING"]
    # A suspended leaf remains RUNNING. Prefer the guard that blocked it.
    blockers = [n for n in running if n["feedback"] and
                n["name"] in ("IsSensorDataOk", "WaitRtkPrecise", "PauseGate", "任务暂停监护_可恢复")]
    active = blockers[0] if blockers else max(running, key=lambda n: n["depth"], default=None)
    return {
        "tree_name": tree_name or tree.name,
        "root_status": tree.status.name,
        "mission_status": mission_status or "",
        "active_phase": active["name"] if active else "",
        "active_feedback": active["feedback"] if active else "",
        "nodes": nodes,
    }


def render_ascii_tree(snapshot, colored=True):
    """把 snapshot_tree() 的输出渲染为缩进状态树文本。

    colored=True 用 ANSI 色：RUNNING 蓝 / SUCCESS 绿 / FAILURE 红 / INVALID 灰
    （反馈信息灰字）；False 用 ●/✓/✗/· 字符标记（适合非终端/日志）。
    """
    lines = []
    for node in snapshot["nodes"]:
        indent = "  " * node["depth"]
        status = node["status"]
        mark = STATUS_SYMBOLS.get(status, "?")
        if colored:
            color = STATUS_COLORS.get(status, "")
            head = "{}{} {:<8s}{}".format(color, mark, status, _COLOR_RESET)
        else:
            head = "{} {:<8s}".format(mark, status)
        line = "{}{} {}".format(indent, head, node["name"])
        if node["feedback"]:
            if colored:
                line += "  \033[90m\u2014 {}\033[0m".format(node["feedback"])
            else:
                line += "  \u2014 " + node["feedback"]
        lines.append(line)
    return "\n".join(lines)
