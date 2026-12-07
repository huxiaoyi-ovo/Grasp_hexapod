"""六足总控制器与公共安全执行层。

功能：
    管理APPROACH和CLIMB两种模式，维护公共足端目标，执行工作空间、
    足端/连杆碰撞检查，并用DLS将笛卡尔足端误差转换为关节目标。
输入：
    q_cur.shape=(6,3)，单位rad；当前模式指令或观测数据。
输出：
    q_des.shape=(6,3)，顺序为lb、lf、lm、rb、rf、rm，每腿thigh、knee、ankle。
结构：
    模式目标生成 -> 足端可行性检查 -> 坐标转换 -> DLS -> 关节碰撞保护。
边界：
    不直接调用Isaac Gym、ROS或舵机SDK；仿真和实机共用本控制逻辑。
"""

import numpy as np

from approach_mode import ApproachMode
from climb_mode import ClimbMode
from kinematics import (
    FOOT_RADIUS,
    JOINT_LOWER,
    JOINT_UPPER,
    JOINT_VELOCITY_LIMIT,
    Q_CLIMB_PREP,
    Q_STAND,
    GraspKinematic,
)
from utils import (
    package_config_path,
    transform_points,
    wrap_angle,
    yaw_from_transform,
)


# 当前简化URDF碰撞盒对应的控制器碰撞模型。
LINK_COLLISION_RADII = np.array(
    [
        np.hypot(0.025 / 2.0, 0.025 / 2.0),
        np.hypot(0.022 / 2.0, 0.022 / 2.0),
        np.hypot(0.022 / 2.0, 0.022 / 2.0),
    ],
    dtype=np.float64,
)
COLLISION_MARGIN = 0.003
BODY_COLLISION_RADIUS = 0.097
BODY_COLLISION_Z_MIN = 0.0
BODY_COLLISION_Z_MAX = 0.121
MIN_FOOT_CLEARANCE = 2.0 * FOOT_RADIUS + COLLISION_MARGIN

# 攀爬准备过渡（行走站姿 -> Q_CLIMB_PREP）的冻结参数。
CLIMB_PREP_CLEARANCE_M = 0.030  # 摆动足净空
CLIMB_PREP_LIFT_DURATION_S = 0.60  # S1/S3 单组迈步时长
CLIMB_PREP_HOLD_DURATION_S = 0.10  # S2/S4 保持
CLIMB_PREP_LOWER_DURATION_S = 1.20  # S5 机身下降
CLIMB_PREP_JOINT_MARGIN_RAD = 0.05  # 关节限位余量
CLIMB_PREP_SPEED_LIMIT_RAD_S = 3.0  # 逐帧关节速度上限
CLIMB_PREP_GROUP_A = (0, 1, 5)  # 与 ApproachMode 的三角步态 A 组一致

WORKSPACE_BOUNDARY_PATH = package_config_path("workspace_bounds.csv")
# 按 LEG_NAMES (lb, lf, lm, rb, rf, rm) 的分腿髋偏航安全扇区（rad）。
# 前后腿在 Q_STAND 预偏 10° 的外展侧放宽到 40°，内侧与中腿取 32°：
# 相邻腿最坏对向和 72°（前后与中腿）/ 64°（左右前后腿），均低于 83° 胶囊碰撞阈值。
WORKSPACE_BETA_LOWER = np.deg2rad(
    np.array([-40.0, -32.0, -32.0, -32.0, -40.0, -32.0], dtype=np.float64)
)
WORKSPACE_BETA_UPPER = np.deg2rad(
    np.array([32.0, 40.0, 32.0, 40.0, 32.0, 32.0], dtype=np.float64)
)
WORKSPACE_NUMERICAL_TOLERANCE = 1e-9


class MissionStateMachine:
    """调度自动接近、攀爬和对接交接状态。"""

    IDLE, APPROACH, FAIL_LANDING, PREPARE_CLIMB, CLIMB, DOCK, FAILED = (
        "IDLE",
        "APPROACH",
        "FAIL_LANDING",
        "PREPARE_CLIMB",
        "CLIMB",
        "DOCK",
        "FAILED",
    )

    def __init__(self, controller):
        self.controller = controller
        self.state = self.IDLE
        self.reason = ""
        self.climb_config = None
        self.climb_start_stage_index = 0
        self.climb_end_stage_index = None
        self.climb_hardware_execution = False
        self.approach_elapsed_s = 0.0
        self.approach_timeout_s = 60.0
        self.prepare_elapsed_s = 0.0
        self.prepare_settle_s = 0.0
        self.last_prepare_joint_error_rad = np.inf
        self.last_prepare_world_foot_error_m = np.inf
        self.last_prepare_position_error_m = np.inf
        self.last_prepare_yaw_error_rad = np.inf
        self.approach_target_pose_pv = None
        self.approach_position_tolerance_m = 0.01
        self.approach_yaw_tolerance_rad = np.deg2rad(1.0)
        self.prepare_retry_count = 0
        self.max_prepare_retries = 3
        self.posture_prepared = False
        self.prepare_previous_pose_pv = None
        self.prepare_previous_stamp = 0.0
        self.last_prepare_linear_speed_m_s = np.inf
        self.last_prepare_angular_speed_rad_s = np.inf
        self.prepare_linear_speed_limit_m_s = 0.01
        self.prepare_angular_speed_limit_rad_s = np.deg2rad(1.0)
        self.final_position_error_m = np.inf
        self.final_orientation_error_rad = np.inf
        self.final_world_foot_error_m = np.inf
        self.final_position_tolerance_m = 0.03
        self.final_orientation_tolerance_rad = np.deg2rad(5.0)
        self.final_world_foot_tolerance_m = 0.03
        self.pending_failure_reason = ""

    def start(
        self,
        navigation_state,
        climb_config,
        start_stage_index=0,
        end_stage_index=None,
        approach_timeout_s=60.0,
        approach_position_tolerance_m=0.01,
        approach_yaw_tolerance_rad=np.deg2rad(1.0),
        climb_hardware_execution=False,
    ):
        """规划自动接近并保存后续攀爬任务。"""

        if self.state in (
            self.APPROACH,
            self.FAIL_LANDING,
            self.PREPARE_CLIMB,
            self.CLIMB,
        ):
            raise ValueError("full mission is already running")
        if (
            self.controller.climb_prep_active
            or self.controller.climb_prep_posture_held
        ):
            raise ValueError(
                "return to the walking stance (B) before starting a mission"
            )
        self.controller.climb_mode._validate_config(climb_config)
        self.controller.set_mode(self.controller.APPROACH)
        self.controller.reset_active = False
        self.climb_config = climb_config
        self.climb_start_stage_index = int(start_stage_index)
        self.climb_end_stage_index = (
            len(climb_config["stages"]) - 1
            if end_stage_index is None
            else int(end_stage_index)
        )
        self.climb_hardware_execution = bool(climb_hardware_execution)
        self.approach_elapsed_s = 0.0
        self.approach_timeout_s = float(approach_timeout_s)
        if self.approach_timeout_s <= 0.0:
            raise ValueError("approach_timeout_s must be positive")
        self.approach_position_tolerance_m = float(
            approach_position_tolerance_m
        )
        self.approach_yaw_tolerance_rad = float(
            approach_yaw_tolerance_rad
        )
        if (
            self.approach_position_tolerance_m <= 0.0
            or self.approach_yaw_tolerance_rad <= 0.0
        ):
            raise ValueError("full mission approach tolerances must be positive")
        self.controller.approach_mode.position_tolerance = (
            self.approach_position_tolerance_m
        )
        self.controller.approach_mode.yaw_tolerance = (
            self.approach_yaw_tolerance_rad
        )
        self.reason = ""
        self.prepare_elapsed_s = 0.0
        self.prepare_settle_s = 0.0
        self.last_prepare_joint_error_rad = np.inf
        self.last_prepare_world_foot_error_m = np.inf
        self.last_prepare_position_error_m = np.inf
        self.last_prepare_yaw_error_rad = np.inf
        self.prepare_retry_count = 0
        self.posture_prepared = False
        self.prepare_previous_pose_pv = None
        self.prepare_previous_stamp = 0.0
        self.last_prepare_linear_speed_m_s = np.inf
        self.last_prepare_angular_speed_rad_s = np.inf
        self.final_position_error_m = np.inf
        self.final_orientation_error_rad = np.inf
        self.final_world_foot_error_m = np.inf
        self.pending_failure_reason = ""

        result = self.controller.start_autonomous_approach(
            navigation_state
        )
        if result.failed:
            self.state = self.FAILED
            self.reason = result.reason
        else:
            self.state = self.APPROACH
            self.approach_target_pose_pv = (
                result.target_pose_pv.copy()
            )
        return result

    def cancel(self, reason="cancelled"):
        """取消自动任务并回到空闲调度状态。"""

        if self.state == self.APPROACH:
            self.controller.approach_mode.cancel_autonomous_approach(
                reason
            )
        self.state = self.IDLE
        self.reason = reason
        self.climb_config = None

    def update(self, q_cur, navigation_state):
        """推进当前任务阶段；成功门槛来自各子模式。"""

        command = np.zeros(4, dtype=np.float64)
        if self.state == self.APPROACH:
            self.approach_elapsed_s += self.controller.dt
            result = self.controller.approach_mode.update(
                command,
                navigation_state,
            )
            if result.failed:
                self.pending_failure_reason = result.reason
                if (
                    self.controller.approach_mode.gait_started
                    or self.controller.approach_mode.transfer_active
                ):
                    self.state = self.FAIL_LANDING
                else:
                    self.state = self.FAILED
                    self.reason = result.reason
            elif self.approach_elapsed_s >= self.approach_timeout_s:
                self.controller.approach_mode.cancel_autonomous_approach(
                    "approach timeout"
                )
                self.pending_failure_reason = "approach timeout"
                if (
                    self.controller.approach_mode.gait_started
                    or self.controller.approach_mode.transfer_active
                ):
                    self.state = self.FAIL_LANDING
                else:
                    self.state = self.FAILED
                    self.reason = self.pending_failure_reason
            elif result.ready_for_climb:
                self.approach_target_pose_pv = (
                    result.target_pose_pv.copy()
                )
                self.prepare_elapsed_s = 0.0
                self.prepare_settle_s = 0.0
                if not self.posture_prepared:
                    # 落脚未完成时继续以零指令更新接近步态，六足落地后再开始准备过渡。
                    approach = self.controller.approach_mode
                    if approach.gait_started or approach.transfer_active:
                        return result
                    ok, prep_reason = self.controller.begin_climb_prep(q_cur)
                    if not ok:
                        self.state = self.FAILED
                        self.reason = prep_reason
                        return result
                    self.posture_prepared = True
                self.prepare_previous_pose_pv = (
                    navigation_state.normalized().pv_from_base
                )
                self.prepare_previous_stamp = float(
                    navigation_state.normalized().stamp
                )
                self.state = self.PREPARE_CLIMB
            return result

        if self.state == self.FAIL_LANDING:
            result = self.controller.approach_mode.update(command, None)
            if (
                not self.controller.approach_mode.gait_started
                and not self.controller.approach_mode.transfer_active
            ):
                self.state = self.FAILED
                self.reason = self.pending_failure_reason
            return result

        if self.state == self.PREPARE_CLIMB:
            self.prepare_elapsed_s += self.controller.dt
            self.last_prepare_joint_error_rad = float(
                np.max(np.abs(np.asarray(q_cur) - self.controller.q_climb_prep))
            )
            gate = self.climb_config["settle_gate"]
            if not self.controller.climb_prep_active:
                if navigation_state is None:
                    self.state = self.FAILED
                    self.reason = "navigation state was lost before climb entry"
                    return None
                navigation = navigation_state.normalized()
                if not navigation.valid:
                    self.state = self.FAILED
                    self.reason = "navigation state became invalid before climb entry"
                    return None
                observation_dt = navigation.stamp - self.prepare_previous_stamp
                if observation_dt <= 0.0:
                    return None
                if self.prepare_previous_pose_pv is not None:
                    self.last_prepare_linear_speed_m_s = float(
                        np.linalg.norm(
                            navigation.pv_from_base[:3, 3]
                            - self.prepare_previous_pose_pv[:3, 3]
                        )
                        / observation_dt
                    )
                    relative_rotation = (
                        self.prepare_previous_pose_pv[:3, :3].T
                        @ navigation.pv_from_base[:3, :3]
                    )
                    rotation_cosine = np.clip(
                        (np.trace(relative_rotation) - 1.0) / 2.0,
                        -1.0,
                        1.0,
                    )
                    self.last_prepare_angular_speed_rad_s = float(
                        np.arccos(rotation_cosine) / observation_dt
                    )
                self.prepare_previous_pose_pv = (
                    navigation.pv_from_base.copy()
                )
                self.prepare_previous_stamp = navigation.stamp
                position_error = float(
                    np.linalg.norm(
                        navigation.pv_from_base[:2, 3]
                        - self.approach_target_pose_pv[:2, 3]
                    )
                )
                yaw_error = abs(
                    wrap_angle(
                        yaw_from_transform(self.approach_target_pose_pv)
                        - yaw_from_transform(navigation.pv_from_base)
                    )
                )
                self.last_prepare_position_error_m = position_error
                self.last_prepare_yaw_error_rad = yaw_error
                pose_ready = bool(
                    navigation.valid
                    and position_error
                    <= self.approach_position_tolerance_m
                    and yaw_error <= self.approach_yaw_tolerance_rad
                )
                feet_base = self.controller.kinematic.hip_to_base(
                    self.controller.kinematic.forward(q_cur)
                )
                feet_world = transform_points(
                    navigation.pv_from_base,
                    feet_base,
                )
                target_anchors = np.asarray(
                    self.climb_config["p0"]["anchors_world_m"],
                    dtype=np.float64,
                )
                self.last_prepare_world_foot_error_m = float(
                    np.max(
                        np.linalg.norm(
                            feet_world - target_anchors,
                            axis=1,
                        )
                    )
                )
                if not pose_ready:
                    # 准备姿态下步态已挂起，重启接近不可能再移动机身：直接失败，
                    # 不重试（原重试上限分支随之不可达，已删除）。
                    self.state = self.FAILED
                    self.reason = (
                        "pose drifted after climb-prep; "
                        "press B to return to the walking stance"
                    )
                    return None
                if (
                    self.last_prepare_joint_error_rad
                    <= gate["entry_max_joint_error_rad"]
                    and self.last_prepare_world_foot_error_m
                    <= gate["max_foot_target_error_m"]
                    and self.last_prepare_linear_speed_m_s
                    <= self.prepare_linear_speed_limit_m_s
                    and self.last_prepare_angular_speed_rad_s
                    <= self.prepare_angular_speed_limit_rad_s
                ):
                    # 一个跨很久的新时间戳不能单帧伪造持续稳定。
                    self.prepare_settle_s += min(
                        observation_dt,
                        2.0 * self.controller.dt,
                    )
                else:
                    self.prepare_settle_s = 0.0
                if self.prepare_settle_s >= gate["persistence_s"]:
                    self.controller.enter_climb(
                        q_cur,
                        self.climb_config,
                        self.climb_start_stage_index,
                        self.climb_end_stage_index,
                        hardware_execution=self.climb_hardware_execution,
                    )
                    self.state = self.CLIMB
            if (
                self.state == self.PREPARE_CLIMB
                and self.prepare_elapsed_s
                >= self.controller.reset_duration + 8.0
            ):
                self.state = self.FAILED
                self.reason = (
                    "climb entry posture timeout: joint_error_rad="
                    + "{:.6g}".format(self.last_prepare_joint_error_rad)
                )
            return None

        if self.state == self.CLIMB:
            result = self.controller.climb_mode.update(command, q_cur)
            if self.controller.climb_mode.state == ClimbMode.DONE:
                if self._climb_terminal_ready(q_cur, navigation_state):
                    # 当前仓库尚无可执行的视觉对接器；DOCK先作为终端保持与
                    # 后续DockMode的明确接管点，不能解释为已经完成物理对接。
                    self.controller.set_mode(self.controller.DOCK)
                    self.state = self.DOCK
                else:
                    self.state = self.FAILED
                    self.reason = (
                        "climb terminal observation gate failed: "
                        "position_error_m={:.6g} orientation_error_deg={:.6g} "
                        "world_foot_error_m={:.6g}".format(
                            self.final_position_error_m,
                            np.degrees(self.final_orientation_error_rad),
                            self.final_world_foot_error_m,
                        )
                    )
            elif self.controller.climb_mode.state == ClimbMode.FAILED:
                self.state = self.FAILED
                self.reason = self.controller.climb_mode.failure_reason
            return result

        return None

    def _climb_terminal_ready(self, q_cur, navigation_state):
        """用RTK/IMU位姿与关节FK检查C30几何终态。"""

        if navigation_state is None:
            return False
        navigation = navigation_state.normalized()
        if not navigation.valid:
            return False
        final_stage = self.climb_config["stages"][
            self.climb_end_stage_index
        ]
        target_pose = ClimbMode._world_from_base(
            np.asarray(final_stage["pose_end"], dtype=np.float64)
        )
        actual_pose = navigation.pv_from_base
        self.final_position_error_m = float(
            np.linalg.norm(actual_pose[:3, 3] - target_pose[:3, 3])
        )
        relative_rotation = target_pose[:3, :3].T @ actual_pose[:3, :3]
        rotation_cosine = np.clip(
            (np.trace(relative_rotation) - 1.0) / 2.0,
            -1.0,
            1.0,
        )
        self.final_orientation_error_rad = float(
            np.arccos(rotation_cosine)
        )
        feet_base = self.controller.kinematic.hip_to_base(
            self.controller.kinematic.forward(q_cur)
        )
        feet_world = transform_points(actual_pose, feet_base)
        target_feet_world = np.asarray(
            final_stage["anchor_knots"][-1],
            dtype=np.float64,
        )
        self.final_world_foot_error_m = float(
            np.max(
                np.linalg.norm(
                    feet_world - target_feet_world,
                    axis=1,
                )
            )
        )
        return bool(
            self.final_position_error_m <= self.final_position_tolerance_m
            and self.final_orientation_error_rad
            <= self.final_orientation_tolerance_rad
            and self.final_world_foot_error_m
            <= self.final_world_foot_tolerance_m
        )


class GraspController:
    """六足控制器
    速度指令
        -> 足端步态规划（base_link坐标系）
        -> 转换到各腿hip坐标系
        -> 阻尼雅可比
        -> q_des"""

    APPROACH = "approach"
    CLIMB = "climb"
    DOCK = "dock"

    def __init__(
        self,
        dt,
        enable_link_collision_check=False,
        climb_timeout_uses_wall_time=True,
    ):
        self.dt = dt
        self.enable_link_collision_check = bool(
            enable_link_collision_check
        )
        self.climb_timeout_uses_wall_time = bool(
            climb_timeout_uses_wall_time
        )
        self.kinematic = GraspKinematic()
        self.workspace_boundary = np.loadtxt(
            WORKSPACE_BOUNDARY_PATH,
            delimiter=",",
        )

        self.q_init = Q_STAND.copy()  # shape == (6, 3)
        self.q_des = self.q_init.copy()  # shape == (6, 3)

        self.foot_init_hip = self.kinematic.forward(self.q_init)  # shape == (6, 3)
        self.foot_init_base = self.kinematic.hip_to_base(self.foot_init_hip)

        self.foot_current_hip = self.foot_init_hip.copy()  # shape == (6, 3)

        self.foot_desired_base = self.foot_init_base.copy()
        self.foot_desired_base_prev = self.foot_desired_base.copy()  # 前馈差分用
        # 普通行走每帧只保留廉价的足端工作空间/间距门。
        self.enable_workspace_check = True
        self.foot_desired_hip = self.foot_init_hip.copy()  # shape == (6, 3)

        self.base_height_at_stand = (
            FOOT_RADIUS - np.mean(self.foot_init_base[:, 2])
        )

        # 攀爬准备姿态（旧默认站姿Q_CLIMB_PREP）：行走站姿Q_STAND通过抬脚换位过渡到它。
        self.q_climb_prep = Q_CLIMB_PREP.copy()
        self.foot_climb_prep_base = self.kinematic.hip_to_base(
            self.kinematic.forward(self.q_climb_prep)
        )
        self.base_height_at_climb_prep = (
            FOOT_RADIUS - np.mean(self.foot_climb_prep_base[:, 2])
        )
        # 过渡执行中/完成后保持；保持期间步态不得把机身拉回行走高度。
        self.climb_prep_active = False
        self.climb_prep_posture_held = False
        # 5段帧数（S1 A组、S2保持、S3 B组、S4保持、S5降机身）与逐帧关节目标
        # （下标k为第k帧结束时的目标，下标0为起点）。
        self.climb_prep_segment_frames = (0, 0, 0, 0, 0)
        self._climb_prep_schedule = None
        self._climb_prep_frame = 0

        # A使能和B复位都用五次曲线平滑回到标准站姿。
        # 2 s五次曲线让整机从任意当前姿态平滑回到Q_STAND。
        self.reset_duration = 2.0
        self.reset_time = 0.0
        self.reset_active = False
        self.reset_start_q = self.q_init.copy()

        # 关节空间覆盖：6 项，None 或 (3,) 关节角。存在时该腿跳过 DLS，限位、
        # 单帧速度限幅、碰撞守卫仍照常作用于所有腿。每个控制周期开头清空，仅由
        # 攀爬在本周期内设置；set_mode/reset_to_stand/abort_climb 同样清空。
        self.joint_override = [None] * 6

        self.last_link_collision_free = np.ones(6, dtype=bool)
        # Observation-only per-update telemetry; it never feeds control.
        self.last_update_velocity_limit_clip_count = 0
        self.last_update_collision_guard_hold_count = 0

        self.approach_mode = ApproachMode(self)
        self.climb_mode = ClimbMode(self)
        # Dock入口的默认姿态来自compact配置的明确末帧快照。
        # B复位和ClimbMode状态清理都不会清除该缓存。
        self.climb_terminal_q = self.climb_mode.terminal_joints()
        self.dock_mode = None
        self.mission = MissionStateMachine(self)
        self.mode = self.APPROACH
        self.last_mode_result = None

        if not self._workspace_feasible(self.foot_init_base).all():
            raise ValueError("Q_STAND is outside the safe workspace")
        if not self._link_collision_free(self.q_init).all():
            raise ValueError("Q_STAND contains a link collision")
        if not self._workspace_feasible(self.foot_climb_prep_base).all():
            raise ValueError("Q_CLIMB_PREP is outside the safe workspace")
        if not self._link_collision_free(self.q_climb_prep).all():
            raise ValueError("Q_CLIMB_PREP contains a link collision")

    @staticmethod
    def _smooth_step(phase):
        return 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5

    def _workspace_feasible(self, foot_positions_base):
        """判断六个候选足端是否位于离线生成的安全工作空间。"""

        foot_positions_hip = self.kinematic.base_to_hip(
            foot_positions_base
        )
        rho = np.linalg.norm(foot_positions_hip[:, :2], axis=1)
        beta = np.arctan2(
            foot_positions_hip[:, 1],
            foot_positions_hip[:, 0],
        )
        z = foot_positions_hip[:, 2]

        boundary_z = self.workspace_boundary[:, 0]
        rho_min = np.interp(
            z,
            boundary_z,
            self.workspace_boundary[:, 1],
        )
        rho_max = np.interp(
            z,
            boundary_z,
            self.workspace_boundary[:, 2],
        )

        return (
            (z >= boundary_z[0] - WORKSPACE_NUMERICAL_TOLERANCE)
            & (z <= boundary_z[-1] + WORKSPACE_NUMERICAL_TOLERANCE)
            & (rho >= rho_min - WORKSPACE_NUMERICAL_TOLERANCE)
            & (rho <= rho_max + WORKSPACE_NUMERICAL_TOLERANCE)
            & (beta >= WORKSPACE_BETA_LOWER - WORKSPACE_NUMERICAL_TOLERANCE)
            & (beta <= WORKSPACE_BETA_UPPER + WORKSPACE_NUMERICAL_TOLERANCE)
        )

    def _project_workspace(self, foot_positions_base):
        """把候选足端连续投影到安全工作空间边界内。"""

        foot_positions_hip = self.kinematic.base_to_hip(
            foot_positions_base
        )
        boundary_z = self.workspace_boundary[:, 0]

        z = np.clip(
            foot_positions_hip[:, 2],
            boundary_z[0],
            boundary_z[-1],
        )
        beta = np.clip(
            np.arctan2(
                foot_positions_hip[:, 1],
                foot_positions_hip[:, 0],
            ),
            WORKSPACE_BETA_LOWER,
            WORKSPACE_BETA_UPPER,
        )
        rho = np.linalg.norm(foot_positions_hip[:, :2], axis=1)
        rho_min = np.interp(
            z,
            boundary_z,
            self.workspace_boundary[:, 1],
        )
        rho_max = np.interp(
            z,
            boundary_z,
            self.workspace_boundary[:, 2],
        )
        rho = np.clip(rho, rho_min, rho_max)

        foot_positions_hip[:, 0] = rho * np.cos(beta)
        foot_positions_hip[:, 1] = rho * np.sin(beta)
        foot_positions_hip[:, 2] = z
        return self.kinematic.hip_to_base(foot_positions_hip)

    @staticmethod
    def _segment_distance(a_start, a_end, b_start, b_end):
        """计算两条三维有限线段之间的最短距离。"""

        direction_a = a_end - a_start
        direction_b = b_end - b_start
        start_delta = a_start - b_start

        length_a_sq = np.dot(direction_a, direction_a)
        length_b_sq = np.dot(direction_b, direction_b)
        direction_dot = np.dot(direction_a, direction_b)
        a_start_dot = np.dot(direction_a, start_delta)
        b_start_dot = np.dot(direction_b, start_delta)

        denominator = (
            length_a_sq * length_b_sq
            - direction_dot**2
        )
        if denominator > 1e-12:
            scale_a = np.clip(
                (
                    direction_dot * b_start_dot
                    - a_start_dot * length_b_sq
                )
                / denominator,
                0.0,
                1.0,
            )
        else:
            scale_a = 0.0

        scale_b = (
            direction_dot * scale_a + b_start_dot
        ) / length_b_sq

        # 如果B的最近点落在线段外，把它固定在端点，
        # 再重新求A线段上的最近点。
        if scale_b < 0.0:
            scale_b = 0.0
            scale_a = np.clip(
                -a_start_dot / length_a_sq,
                0.0,
                1.0,
            )
        elif scale_b > 1.0:
            scale_b = 1.0
            scale_a = np.clip(
                (direction_dot - a_start_dot) / length_a_sq,
                0.0,
                1.0,
            )

        closest_a = a_start + scale_a * direction_a
        closest_b = b_start + scale_b * direction_b
        return np.linalg.norm(closest_a - closest_b)

    def _foot_collision_free(self, foot_positions_base):
        """规划层足端球碰撞检查，对应expert.py::_CollideCheck。"""

        foot_positions_base = np.asarray(
            foot_positions_base,
            dtype=np.float64,
        ).reshape(6, 3)
        collision_free = np.ones(6, dtype=bool)

        for first_leg in range(6):
            for second_leg in range(first_leg + 1, 6):
                distance = np.linalg.norm(
                    foot_positions_base[first_leg]
                    - foot_positions_base[second_leg]
                )
                if distance < MIN_FOOT_CLEARANCE:
                    collision_free[first_leg] = False
                    collision_free[second_leg] = False

        return collision_free

    def _same_leg_collision_free(self, collision_points):
        """检查thigh与实际L形ankle两段非相邻胶囊的自碰撞。"""

        collision_free = np.ones(6, dtype=bool)
        self_clearance = (
            LINK_COLLISION_RADII[0]
            + LINK_COLLISION_RADII[2]
            + COLLISION_MARGIN
        )
        for leg_index in range(6):
            thigh_start = collision_points[leg_index, 0]
            thigh_end = collision_points[leg_index, 1]
            for ankle_start, ankle_end in (
                (collision_points[leg_index, 2], collision_points[leg_index, 3]),
                (collision_points[leg_index, 3], collision_points[leg_index, 4]),
            ):
                if self._segment_distance(
                    thigh_start, thigh_end, ankle_start, ankle_end
                ) < self_clearance:
                    collision_free[leg_index] = False
                    break
        return collision_free

    def _link_collision_free(self, joint_angles):
        """用URDF碰撞盒等效胶囊检查整机连杆自碰撞。"""

        points = self.kinematic.link_points_base(joint_angles)
        collision_points = self.kinematic.collision_points_base(joint_angles)
        collision_free = np.ones(6, dtype=bool)

        collision_free &= self._same_leg_collision_free(collision_points)

        # 六条腿两两检查，共15组；每组检查3×3个胶囊组合。
        for first_leg in range(6):
            for second_leg in range(first_leg + 1, 6):
                pair_collision = False

                for first_link in range(3):
                    for second_link in range(3):
                        distance = self._segment_distance(
                            points[first_leg, first_link],
                            points[first_leg, first_link + 1],
                            points[second_leg, second_link],
                            points[second_leg, second_link + 1],
                        )
                        clearance = (
                            LINK_COLLISION_RADII[first_link]
                            + LINK_COLLISION_RADII[second_link]
                            + COLLISION_MARGIN
                        )
                        if distance < clearance:
                            pair_collision = True
                            break

                    if pair_collision:
                        break

                if pair_collision:
                    collision_free[first_leg] = False
                    collision_free[second_leg] = False

        # thigh根部从机身内部安装，因此只检查knee和ankle。
        body_start = np.array(
            [0.0, 0.0, BODY_COLLISION_Z_MIN],
            dtype=np.float64,
        )
        body_end = np.array(
            [0.0, 0.0, BODY_COLLISION_Z_MAX],
            dtype=np.float64,
        )
        for leg_index in range(6):
            for link_index in (1, 2):
                distance = self._segment_distance(
                    points[leg_index, link_index],
                    points[leg_index, link_index + 1],
                    body_start,
                    body_end,
                )
                clearance = (
                    BODY_COLLISION_RADIUS
                    + LINK_COLLISION_RADII[link_index]
                    + COLLISION_MARGIN
                )
                if distance < clearance:
                    collision_free[leg_index] = False

        return collision_free

    def collision_guard(self, q_candidate, q_current):
        """普通行走跳过整机扫描，其他模式按配置检查连杆。"""

        q_candidate = np.asarray(
            q_candidate,
            dtype=np.float64,
        ).reshape(6, 3)
        q_current = np.asarray(
            q_current,
            dtype=np.float64,
        ).reshape(6, 3)
        if self.mode == self.APPROACH:
            # 普通行走的足端轨迹已经过工作空间投影和足间距。
            # 连续从站姿出发时不再每帧执行整机胶囊扫描。
            self.last_link_collision_free[:] = True
            return q_candidate
        if not self.enable_link_collision_check:
            # 仅绕过耗时的整机连杆胶囊碰撞检查。候选姿态在到达这里前
            # 仍经过工作空间、足端间距和关节限位约束。
            self.last_link_collision_free[:] = True
            return q_candidate

        self.last_link_collision_free = self._link_collision_free(
            q_candidate
        )
        if self.last_link_collision_free.all():
            return q_candidate
        return q_current.copy()

    def _sync_actual_feet(self, q_cur):
        """用当前反馈同步模式交接的足端参考。"""

        q_cur = np.asarray(q_cur, dtype=np.float64).reshape(6, 3)
        feet_base = self.kinematic.hip_to_base(self.kinematic.forward(q_cur))
        self.foot_desired_base[:] = feet_base
        self.foot_desired_base_prev[:] = feet_base
        self.q_des = q_cur.copy()
        return feet_base

    def _commit_workspace_candidate(self, candidate_base):
        """连续投影并提交足端候选，碰撞时才保持旧目标。"""

        candidate_base = np.asarray(
            candidate_base,
            dtype=np.float64,
        ).reshape(6, 3)

        # 可行候选直接使用；只有越界时才做连续投影，
        # 避免每帧重复执行无意义的坐标裁剪。
        safe_candidate = candidate_base
        if (
            self.enable_workspace_check
            and not self._workspace_feasible(candidate_base).all()
        ):
            safe_candidate = self._project_workspace(candidate_base)

        if not self._foot_collision_free(safe_candidate).all():
            return False
        self.foot_desired_base[:] = safe_candidate
        return True

    def reset_to_stand(self, q_cur):
        """从当前关节角平滑回到标准站姿。"""
        # B是全局恢复动作，必须退出攀爬状态再执行站立轨迹。
        self.mission.cancel("reset to stand")
        self.abort_climb()
        self.exit_dock(q_cur)
        self.set_mode(self.APPROACH)
        # 回行走站姿同时取消攀爬准备过渡与保持。
        self.climb_prep_active = False
        self.climb_prep_posture_held = False
        self._climb_prep_schedule = None
        self._climb_prep_frame = 0
        self.prepare_climb_entry(q_cur)

    def prepare_climb_entry(self, q_cur):
        """从当前关节角平滑整理到compact要求的标准站姿。"""

        self.reset_start_q = np.asarray(
            q_cur,
            dtype=np.float64,
        ).reshape(6, 3).copy()
        self.reset_time = 0.0
        self.reset_active = True

        self.approach_mode.reset()

    @staticmethod
    def _leg_ik(kinematic, leg, target_hip, q_seed):
        """单腿数值逆解（与ApproachMode._leg_ik相同的Newton迭代与收敛判据）。"""

        q = np.array(q_seed, dtype=np.float64)
        identity = np.eye(3)
        for _ in range(50):
            error = target_hip - kinematic.forward_leg(leg, q)
            if np.linalg.norm(error) < 1e-10:
                break
            jacobian = kinematic.jacobian_leg(leg, q)
            q = q + np.linalg.solve(
                jacobian.T @ jacobian + 1e-9 * identity,
                jacobian.T @ error,
            )
        error = target_hip - kinematic.forward_leg(leg, q)
        return q, bool(np.linalg.norm(error) <= 1e-6)

    def _plan_climb_prep(self, q_start):
        """规划并校验整段过渡调度；返回(调度(含起点帧), 段帧数, 原因)，失败时调度为None。"""

        kinematic = self.kinematic
        lift_frames = int(round(CLIMB_PREP_LIFT_DURATION_S / self.dt))
        hold_frames = int(round(CLIMB_PREP_HOLD_DURATION_S / self.dt))
        lower_frames = int(round(CLIMB_PREP_LOWER_DURATION_S / self.dt))
        segment_frames = (
            lift_frames, hold_frames, lift_frames, hold_frames, lower_frames
        )
        if lift_frames < 2 or hold_frames < 1 or lower_frames < 2:
            return None, segment_frames, (
                "climb prep frame count is too small for the control period"
            )

        # 中间目标：足端xy取准备姿态，z保持当前地面高度，IK以Q_CLIMB_PREP为初值。
        start_base = kinematic.hip_to_base(kinematic.forward(q_start))
        mid_base = self.foot_climb_prep_base.copy()
        mid_base[:, 2] = start_base[:, 2]
        mid_hip = kinematic.base_to_hip(mid_base)
        q_mid = np.empty((6, 3), dtype=np.float64)
        for leg in range(6):
            q_mid[leg], ok = self._leg_ik(
                kinematic, leg, mid_hip[leg], self.q_climb_prep[leg]
            )
            if not ok:
                return None, segment_frames, (
                    f"climb prep mid-target IK failed on leg {leg}"
                )

        # 摆动腿：五次平滑+仅膝关节抬腿鼓包；幅值二分到21个采样点上峰值净空30 mm。
        def base_pose(leg, u):
            return q_start[leg] + (q_mid[leg] - q_start[leg]) * self._smooth_step(u)

        def bump(u):
            return 64.0 * u**3 * (1.0 - u) ** 3

        lift_amplitude = np.zeros(6, dtype=np.float64)  # 带符号 s*A
        for leg in range(6):
            q_half = base_pose(leg, 0.5)
            sign = (
                1.0
                if kinematic.jacobian_leg(leg, q_half)[2, 1] >= 0.0
                else -1.0
            )
            ground_z_hip = mid_hip[leg][2]

            def peak_height(amplitude, leg=leg, sign=sign, ground_z_hip=ground_z_hip):
                peak = -1e300
                for sample in range(21):
                    u = sample / 20.0
                    q_lift = base_pose(leg, u).copy()
                    q_lift[1] += sign * amplitude * bump(u)
                    peak = max(
                        peak,
                        kinematic.forward_leg(leg, q_lift)[2] - ground_z_hip,
                    )
                return peak

            low, high = 0.0, 1.2
            for _ in range(60):
                middle = 0.5 * (low + high)
                if peak_height(middle) < CLIMB_PREP_CLEARANCE_M:
                    low = middle
                else:
                    high = middle
            amplitude = 0.5 * (low + high)
            if peak_height(1.2) < CLIMB_PREP_CLEARANCE_M:
                amplitude = 1.2
            lift_amplitude[leg] = sign * amplitude

        def swing_pose(leg, u):
            q = base_pose(leg, u).copy()
            q[1] += lift_amplitude[leg] * bump(u)
            return q

        total_frames = 2 * lift_frames + 2 * hold_frames + lower_frames
        schedule = np.repeat(
            np.asarray(q_start, dtype=np.float64)[np.newaxis],
            total_frames + 1,
            axis=0,
        )
        frame = 0
        group_a = CLIMB_PREP_GROUP_A
        # S1：A组迈步，B组保持。
        for step in range(1, lift_frames + 1):
            q = schedule[frame].copy()
            for leg in group_a:
                q[leg] = swing_pose(leg, step / lift_frames)
            frame += 1
            schedule[frame] = q
        # S2：全部保持。
        for _ in range(hold_frames):
            schedule[frame + 1] = schedule[frame]
            frame += 1
        # S3：B组迈步，A组停在q_m。
        for step in range(1, lift_frames + 1):
            q = schedule[frame].copy()
            for leg in range(6):
                if leg not in group_a:
                    q[leg] = swing_pose(leg, step / lift_frames)
            frame += 1
            schedule[frame] = q
        # S4：全部保持。
        for _ in range(hold_frames):
            schedule[frame + 1] = schedule[frame]
            frame += 1
        # S5：机身下降。足端xy取准备姿态，z由q_m对应高度平滑过渡到准备高度，
        # 逐帧IK以上一帧为初值；末帧精确取Q_CLIMB_PREP。
        for step in range(1, lower_frames + 1):
            blend = self._smooth_step(step / lower_frames)
            target_base = self.foot_climb_prep_base.copy()
            target_base[:, 2] = mid_base[:, 2] + blend * (
                self.foot_climb_prep_base[:, 2] - mid_base[:, 2]
            )
            target_hip = kinematic.base_to_hip(target_base)
            q = schedule[frame].copy()
            if step == lower_frames:
                q = self.q_climb_prep.copy()
            else:
                for leg in range(6):
                    q[leg], ok = self._leg_ik(
                        kinematic, leg, target_hip[leg], schedule[frame][leg]
                    )
                    if not ok:
                        return None, segment_frames, (
                            f"climb prep lowering IK failed on leg {leg} at step {step}"
                        )
            frame += 1
            schedule[frame] = q

        # 接受前整段仿真校验：关节余量、整机连杆碰撞、逐帧关节速度。
        margin = np.minimum(
            schedule[1:] - JOINT_LOWER, JOINT_UPPER - schedule[1:]
        )
        if not (margin >= CLIMB_PREP_JOINT_MARGIN_RAD).all():
            return None, segment_frames, "climb prep joint margin below 0.05 rad"
        speed = np.abs(np.diff(schedule, axis=0)) / self.dt
        if not (speed <= CLIMB_PREP_SPEED_LIMIT_RAD_S).all():
            return None, segment_frames, "climb prep joint speed above 3.0 rad/s"
        for index in range(1, len(schedule)):
            if not self._link_collision_free(schedule[index]).all():
                return None, segment_frames, (
                    f"climb prep link collision at frame {index}"
                )
        return schedule, segment_frames, ""

    def begin_climb_prep(self, q_cur):
        """从行走站姿抬脚换位过渡到Q_CLIMB_PREP；返回(是否开始, 原因)，失败不改状态。"""

        if self.mode != self.APPROACH:
            return False, "climb prep requires APPROACH mode"
        if self.reset_active:
            return False, "climb prep cannot start while the stand reset is active"
        if (
            self.approach_mode.gait_started
            or self.approach_mode.transfer_active
        ):
            return False, "climb prep requires the approach gait to be idle"
        if self.climb_prep_active:
            return False, "climb prep is already active"
        q_cur = np.asarray(q_cur, dtype=np.float64).reshape(6, 3)
        if not np.isfinite(q_cur).all():
            return False, "q_cur must be finite"
        schedule, segment_frames, reason = self._plan_climb_prep(q_cur)
        if schedule is None:
            return False, reason
        self._climb_prep_schedule = schedule
        self.climb_prep_segment_frames = segment_frames
        self._climb_prep_frame = 0
        self.climb_prep_active = True
        self.climb_prep_posture_held = False
        return True, ""

    def climb_entry_needs_prep(self, q_cur, config, start_stage_index=0):
        """非任务攀爬入口是否要先走准备过渡。

        起始阶段为0、q_cur与config.p0.q_rad的最大关节差超过入口门限，且准备姿态
        尚未保持（已保持则直接进入，由入口门限把关）。
        """

        if start_stage_index != 0 or self.climb_prep_posture_held:
            return False
        q_cur = np.asarray(q_cur, dtype=np.float64).reshape(6, 3)
        p0_q = np.asarray(config["p0"]["q_rad"], dtype=np.float64).reshape(6, 3)
        entry_error = float(np.max(np.abs(q_cur - p0_q)))
        return entry_error > config["settle_gate"]["entry_max_joint_error_rad"]

    def start_autonomous_approach(self, navigation_state, target_side=None):
        """在APPROACH模式下选择安全接近点并启动固定路径。"""

        if self.mode != self.APPROACH:
            raise ValueError(
                "Autonomous approach requires APPROACH mode"
            )
        return self.approach_mode.plan_autonomous_approach(
            navigation_state,
            target_side=target_side,
        )

    def start_full_mission(
        self,
        navigation_state,
        climb_config,
        start_stage_index=0,
        end_stage_index=None,
        approach_timeout_s=60.0,
        approach_position_tolerance_m=0.01,
        approach_yaw_tolerance_rad=np.deg2rad(1.0),
        climb_hardware_execution=False,
    ):
        """启动APPROACH到CLIMB再到DOCK的自动调度。"""

        return self.mission.start(
            navigation_state,
            climb_config,
            start_stage_index=start_stage_index,
            end_stage_index=end_stage_index,
            approach_timeout_s=approach_timeout_s,
            approach_position_tolerance_m=approach_position_tolerance_m,
            approach_yaw_tolerance_rad=approach_yaw_tolerance_rad,
            climb_hardware_execution=climb_hardware_execution,
        )

    def set_mode(self, mode):
        """切换唯一活动模式。"""

        if mode not in (self.APPROACH, self.CLIMB, self.DOCK):
            raise ValueError(f"Unknown control mode: {mode}")
        self.mode = mode
        self.joint_override = [None] * 6

    def enter_climb(
        self,
        q_cur,
        config=None,
        start_stage_index=0,
        end_stage_index=None,
        hardware_execution=False,
    ):
        """通过唯一入口进入仅仿真的 compact 攀爬。"""
        self.reset_active = False
        # 攀爬入口接管准备姿态：过渡与保持标志在此消耗。
        self.climb_prep_active = False
        self.climb_prep_posture_held = False
        self.exit_dock(q_cur)
        self.set_mode(self.CLIMB)
        self.climb_mode.enter(
            q_cur,
            config,
            start_stage_index=start_stage_index,
            end_stage_index=end_stage_index,
            hardware_execution=hardware_execution,
        )
        self.climb_terminal_q = self.climb_mode.terminal_joints(
            self.climb_mode.config
        )

    def attach_dock_mode(self, dock_mode):
        """附接已由ROS入口配置的DockMode。"""

        if dock_mode is None:
            raise ValueError("dock_mode is required")
        self.dock_mode = dock_mode

    def enter_dock(self, q_cur):
        """保存攀爬末姿态并把DockMode设为唯一活动模式。"""

        if self.dock_mode is None:
            raise RuntimeError("DockMode is not attached")
        q_cur = np.asarray(q_cur, dtype=np.float64).reshape(6, 3)
        if not np.isfinite(q_cur).all():
            raise ValueError("q_cur must be finite")
        # 不依赖ClimbMode当前状态；B回站后仍使用缓存的攀爬末姿态。
        terminal_q = self.climb_terminal_q.copy()
        self.abort_climb()
        self._sync_actual_feet(q_cur)
        self.set_mode(self.DOCK)
        self.dock_mode.enter(q_cur, terminal_q)

    def exit_dock(self, q_cur):
        """结束DockMode并以实际足端作为下一模式入口。"""

        if self.dock_mode is not None and self.dock_mode.active:
            self.dock_mode.exit()
        self._sync_actual_feet(q_cur)

    def replay_climb_prefix(
        self,
        q_cur,
        config,
        end_stage_index,
        max_ticks,
    ):
        """用同一DLS控制链连续回放 compact 前缀并返回关节快照。"""

        self.enter_climb(q_cur, config, 0, end_stage_index)
        command = np.zeros(4, dtype=np.float64)
        for _ in range(max_ticks):
            if self.climb_mode.state != ClimbMode.RUNNING:
                break
            q_cur = self.update(q_cur, command)
        if self.climb_mode.state != ClimbMode.DONE:
            raise RuntimeError(
                "compact CPU prefix replay failed: "
                + self.climb_mode.failure_reason
            )
        return q_cur

    def hold_climb(self):
        if self.mode == self.CLIMB:
            self.climb_mode.hold()

    def resume_climb(self):
        if self.mode == self.CLIMB:
            self.climb_mode.resume()

    def abort_climb(self):
        """停止当前攀爬会话；B复位后只能重新通过入口开始。"""

        self.climb_mode.hold()
        self.climb_mode.state = ClimbMode.IDLE
        self.climb_mode.clear_joint_override()
        self.joint_override = [None] * 6
        self.climb_prep_posture_held = False

    def update(
        self,
        q_cur,
        command,
        navigation_state=None,
        dock_robot_state=None,
    ):
        """执行当前任务模式并输出本周期关节目标。"""
        self.joint_override = [None] * 6
        if self.mission.state != self.mission.IDLE:
            self.last_mode_result = self.mission.update(
                q_cur,
                navigation_state,
            )
        elif self.mode == self.APPROACH:
            self.last_mode_result = self.approach_mode.update(
                command,
                navigation_state,
            )
        elif self.mode == self.CLIMB:
            self.last_mode_result = self.climb_mode.update(command, q_cur)
        elif self.mode == self.DOCK:
            if self.dock_mode is None:
                raise RuntimeError("DockMode is not attached")
            self.last_mode_result = self.dock_mode.update(dock_robot_state)
            joint_target = self.last_mode_result.joint_positions
            if joint_target is not None:
                try:
                    joint_target = np.asarray(
                        joint_target, dtype=np.float64
                    ).reshape(6, 3)
                except (TypeError, ValueError):
                    self.dock_mode.fail_execution("dock joint target shape is invalid")
                    return np.asarray(q_cur, dtype=np.float64).reshape(6, 3).copy()
                if not np.isfinite(joint_target).all():
                    self.dock_mode.fail_execution("dock joint target is non-finite")
                    return np.asarray(q_cur, dtype=np.float64).reshape(6, 3).copy()
                # 入口轨迹已经按公共关节速度生成，不再叠加Dock专属关节限位。
                self.q_des = joint_target.copy()
                return self.q_des

            foot_target = self.last_mode_result.foot_positions_base
            if foot_target is None:
                self.q_des = np.asarray(q_cur, dtype=np.float64).reshape(6, 3).copy()
                return self.q_des
            try:
                foot_target = np.asarray(
                    foot_target, dtype=np.float64
                ).reshape(6, 3)
            except (TypeError, ValueError):
                self.dock_mode.fail_execution("dock foot target shape is invalid")
                return np.asarray(q_cur, dtype=np.float64).reshape(6, 3).copy()
            if not np.isfinite(foot_target).all():
                self.dock_mode.fail_execution("dock foot target is non-finite")
                return np.asarray(q_cur, dtype=np.float64).reshape(6, 3).copy()
            # 与ApproachMode和ClimbMode相同：模式只写足端目标，统一DLS求关节。
            self.foot_desired_base[:] = foot_target
            return self.cal_joint_poses(q_cur)
        else:
            raise ValueError(f"Unknown control mode: {self.mode}")

        q_result = self.cal_joint_poses(q_cur)
        if self.mode == self.CLIMB and self.climb_mode.state == ClimbMode.DONE:
            # 实际完成攀爬后，用公共DLS的最新末帧覆盖默认快照。
            self.climb_terminal_q = q_result.copy()
        return q_result

    def cal_joint_poses(self, q_cur):
        """根据足端目标计算下一周期关节目标"""

        q_cur = np.asarray(q_cur, dtype=np.float64).reshape(6, 3)
        self.last_update_velocity_limit_clip_count = 0
        self.last_update_collision_guard_hold_count = 0

        # 每个控制周期更新。
        self.foot_current_hip = self.kinematic.forward(q_cur)

        if self.reset_active:
            next_reset_time = min(
                self.reset_time + self.dt,
                self.reset_duration,
            )
            phase = next_reset_time / self.reset_duration
            if phase >= 1.0 - 1e-12:
                phase = 1.0
            blend = self._smooth_step(phase)

            # 五次曲线在起点和终点的速度、加速度都为零，
            # 因而B回正和A使能准备不会产生瞬时关节目标跳变。
            q_scheduled = (
                (1.0 - blend) * self.reset_start_q
                + blend * self.q_init
            )
            self.reset_time = next_reset_time
            self.q_des = q_scheduled

            # 回正轨迹结束即进入HOLD；HOLD仍持续发送站姿目标。
            # 不用承重关节的伺服稳态误差阻塞整机状态机。
            if phase >= 1.0:
                self.reset_active = False
                self.foot_desired_base[:] = self.foot_init_base
                self.foot_desired_hip[:] = self.foot_init_hip
                self.approach_mode.finish_reset()

            return self.q_des

        # 攀爬准备过渡：逐帧取预先校验过的关节调度，不经DLS（与回正同样处理）。
        if self.climb_prep_active:
            self._climb_prep_frame += 1
            self.q_des = self._climb_prep_schedule[self._climb_prep_frame].copy()
            self.foot_desired_base[:] = self.kinematic.hip_to_base(
                self.kinematic.forward(self.q_des)
            )
            self.foot_desired_base_prev = self.foot_desired_base.copy()
            if self._climb_prep_frame + 1 >= len(self._climb_prep_schedule):
                self.climb_prep_active = False
                self.climb_prep_posture_held = True
            return self.q_des
        # 过渡完成后保持Q_CLIMB_PREP，直到B复位、中止或攀爬入口。
        if self.climb_prep_posture_held:
            self.q_des = self.q_climb_prep.copy()
            self.foot_desired_base[:] = self.foot_climb_prep_base
            self.foot_desired_base_prev = self.foot_climb_prep_base.copy()
            return self.q_des

        #步态规划在base_link工作，统一转换一下坐标系
        self.foot_desired_hip = self.kinematic.base_to_hip(
            self.foot_desired_base
        )

        position_error = (self.foot_desired_hip - self.foot_current_hip)

        damped_inverse = (self.kinematic.damped_inverse_jacobian(q_cur))
        # 每条腿。
        joint_correction = (
            damped_inverse @ position_error[..., np.newaxis]
        ).squeeze(-1)

        # 前馈: Jacobian 定义在各腿 hip 系，因此先把上一帧目标
        # 转到同一坐标系再差分；禁止将 base_link 速度直接乘 hip Jacobian。
        foot_desired_hip_prev = self.kinematic.base_to_hip(
            self.foot_desired_base_prev
        )
        vel_ff = (
            self.foot_desired_hip - foot_desired_hip_prev
        ) / self.dt
        self.foot_desired_base_prev = self.foot_desired_base.copy()
        joint_ff = (
            damped_inverse @ vel_ff[..., np.newaxis]
        ).squeeze(-1)

        q_raw = (
            q_cur
            + 16.0 * joint_correction * self.dt
            + joint_ff * self.dt
        )
        for leg, override in enumerate(self.joint_override):
            if override is not None:
                # 关节空间段：该腿跳过 DLS 结果，直接取配置关节目标。
                q_raw[leg] = override
        q_candidate = np.clip(q_raw, JOINT_LOWER, JOINT_UPPER)

        # Simulation-only front candidates may request a bounded higher
        # command cap.  Side, non-climb and hardware paths retain the shared
        # 4 rad/s limit exactly.
        velocity_limit = JOINT_VELOCITY_LIMIT
        climb_config = self.climb_mode.config
        if (
            self.mode == self.CLIMB
            and climb_config is not None
            and climb_config.get("climb_orientation") == "front"
            and not self.climb_mode.hardware_execution
        ):
            requested_cap = climb_config.get("simulation_joint_velocity_limit_rad_s")
            if requested_cap is not None:
                velocity_limit = float(requested_cap)
        # 舵机能力兜底: 单帧关节增量限幅
        step = velocity_limit * self.dt
        self.last_update_velocity_limit_clip_count = int(np.count_nonzero(
            np.abs(q_candidate - q_cur) > step
        ))
        q_candidate = np.clip(q_candidate, q_cur - step, q_cur + step)

        # 普通行走已在足端层完成工作空间/间距检查；
        # CLIMB/DOCK可按配置再做完整连杆胶囊检查。
        accepted = self.collision_guard(q_candidate, q_cur)
        self.last_update_collision_guard_hold_count = int(
            not np.array_equal(accepted, q_candidate)
        )
        self.q_des = accepted

        return self.q_des
