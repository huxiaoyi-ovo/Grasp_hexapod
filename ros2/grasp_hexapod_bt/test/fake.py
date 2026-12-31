from grasp_hexapod_bt.hexapod_bt import BridgeContext

SENSOR_NAMES = ("imu", "gps", "rtk", "servo", "stereo", "mono", "encoder")


def _healthy(name):
    return {"online": True, "fresh": True, "freq_hz": 50.0,
            "age_s": 0.02, "reason": ""}


class FakeBridge(BridgeContext):
    """可脚本化的假桥接：switch_mode 按时间线返回 (state, message)。

    script 特殊键：
      mission           "release"/"recover"（任务命令内容）
      task_cmd_value    非法任务命令字符串
      switch_fail_modes [mode, ...]          切这些模式立即 FAILED
      mode_fail         {mode: {"at": t, "message": str}}  到时刻返回 FAILED
      mode_never        [mode, ...]          模式结果永 RUNNING
      abort_at          t 时刻置一次打断事件（ABORT 帧，读后清）
      remote_reset_at   t 时刻模拟 B 键 reset_edge（读后清，同为打断事件）
      pause_windows     [(s, e)]             电平暂停窗口（PAUSE/RESUME）
      mode_timeouts     {mode: 秒}           单模式执行 watchdog 查表
      sensor_bad / sensor_bad_windows / sensor_offline /
      cov_bad_windows / cov_always_bad
      remote_target     "home|walk|climb|dock|spin_search|release"
    times 键：
      task_cmd, deploy, landing, winch_done, 以及各模式完成时刻（mode_<mode>）
    """

    def __init__(self, script=None):
        super().__init__()
        self.t = 0.0
        self.times = {
            "task_cmd": 0.5,
            "deploy": 5.0, "landing": 8.0,
            "winch_done": 70.0, "home_cmd": 72.0,
            "mode_home": 2.0,
            "mode_release": 10.0,
            "mode_spin_search": 11.0,
            "mode_approach": 22.0,
            "mode_climb": 40.0,
            "mode_dock": 60.0,
        }
        self.mission_mode_cmd = "recover"
        self.task_cmd_value = None
        self.switch_fail_modes = []
        self.mode_fail = {}
        self.mode_never = []
        self.sensor_bad = None
        self.sensor_bad_windows = {}
        self.sensor_offline = None
        self.cov_bad_windows = []
        self.cov_always_bad = False
        self.remote_target = "idle"
        self.abort_at = None           # t 时刻置一次打断事件（读后清）
        self.remote_reset_at = None    # t 时刻模拟 B 键（读后清）
        self.pause_windows = []        # [(s, e)] 电平暂停窗口
        self.mode_timeouts = {}        # {mode: 秒} watchdog 查表
        self.switch_log = []          # (t, mode) 记录实际切换进入
        self._active_mode = None
        if script:
            self.times.update(script)
            for key in ("mission", "task_cmd_value", "switch_fail_modes",
                        "mode_fail", "mode_never", "sensor_bad",
                        "sensor_bad_windows", "sensor_offline",
                        "cov_bad_windows", "cov_always_bad", "remote_target",
                        "abort_at", "remote_reset_at", "pause_windows",
                        "mode_timeouts"):
                if key in script:
                    setattr(self, "mission_mode_cmd" if key == "mission" else key,
                            script[key])

    def _done(self, key):
        return self.t >= self.times[key]

    def _mode_done(self, mode):
        return self.t >= self.times.get("mode_" + mode, 1e9)

    # ---- 传感器 ----
    def sensor_health(self):
        report = {name: _healthy(name) for name in SENSOR_NAMES}
        if self.sensor_bad and self.sensor_bad in report:
            entry = report[self.sensor_bad]
            entry.update({"fresh": False, "freq_hz": 0.0,
                          "age_s": 9.99, "reason": "频率 0Hz"})
        for name, windows in self.sensor_bad_windows.items():
            if name in report and any(s <= self.t <= e for s, e in windows):
                entry = report[name]
                entry.update({"fresh": False, "freq_hz": 0.0,
                              "age_s": 9.99, "reason": "瞬时数据中断"})
        if self.sensor_offline and self.sensor_offline in report:
            entry = report[self.sensor_offline]
            entry.update({"online": False, "fresh": False, "freq_hz": 0.0,
                          "age_s": 9.99, "reason": "离线/无消息"})
        return report

    def is_landing_confirmed(self):
        if not self.sensor_health()["encoder"]["fresh"]:
            return False        # 编码器数据中断：视为未落地，等待恢复
        return self._done("landing")

    def rtk_covariance_ok(self):
        if self.cov_always_bad:
            return False
        return not any(s <= self.t <= e for s, e in self.cov_bad_windows)

    def hold_motion(self, reason):
        pass

    # ---- 异常打断（两级） ----
    def poll_abort_command(self):
        # 事件读后清：ABORT 帧与 B 键同为一次性打断
        for key in ("abort_at", "remote_reset_at"):
            at = getattr(self, key)
            if at is not None and self.t >= at:
                setattr(self, key, None)
                return True
        return False

    def is_paused(self):
        return any(s <= self.t <= e for s, e in self.pause_windows)

    def mode_timeout(self, mode):
        return self.mode_timeouts.get(mode)

    # ---- 模式执行（返回最终结果 state/message） ----
    def switch_mode(self, target_mode):
        if target_mode in self.switch_fail_modes:
            return ("FAILED", "模式 {} 被拒绝".format(target_mode))
        # 幂等：已在目标模式不重复记录；切到新模式则记录一次
        if self._active_mode != target_mode:
            self._active_mode = target_mode
            self.switch_log.append((self.t, target_mode))
        if target_mode in self.mode_fail:
            cfg = self.mode_fail[target_mode]
            if self.t >= cfg.get("at", 0.0):
                return ("FAILED", cfg.get("message", "失败"))
        if target_mode in self.mode_never:
            return ("RUNNING", "")
        if self._mode_done(target_mode):
            return ("SUCCESS", "")
        return ("RUNNING", "")

    # ---- 任务/LoRa ----
    def receive_task_command(self):
        if not self._done("task_cmd"):
            return None
        value = self.task_cmd_value or self.mission_mode_cmd
        self.task_cmd_value = self.mission_mode_cmd = None
        return value

    def wait_deployment(self, dt):
        return self._done("deploy")

    def wait_winch_hoisted(self, dt):
        return self._done("winch_done")

    def wait_home_cmd(self, dt):
        return self._done("home_cmd")

    # ---- 遥控（仅测试链） ----
    def read_remote_cmd(self):
        return {"mode": self.remote_target,
                "vx": 0.0, "vy": 0.0, "vyaw": 0.0,
                "reset_edge": False, "enable_edge": False,
                "climb_edge": False, "dock_edge": False}
