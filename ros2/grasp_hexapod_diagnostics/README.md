# ROS 2 运动记录离线分析

加载 ROS 2 和工作区安装环境后运行。传入 rosbag2 目录或单个 .db3、.mcap 文件。必须指定实例命名空间，可省略前导斜线。

```bash
ros2 run grasp_hexapod_diagnostics motion_diag_analyze /path/to/bag --namespace hexapod_sim/test
```

依赖 rosbag2_py、SQLite3 存储插件、NumPy、PyYAML 及本工作区消息。MCAP 需要相应存储插件。程序只读 CDR 消息，不启动 ROS 节点、不回放或发送命令，不自动生成报告文件。统计指标由包内的 `grasp_hexapod_diagnostics._metrics` 模块计算。

## 输入

- 所选实例下的 lb、lf、lm、rb、rf、rm 各需一对 `*_pos` 和 `*_des`。反馈为 `sensor_msgs/msg/JointState`，按三关节的原名重排至 thigh、knee、ankle。反馈用 header 时间，保留记录接收时间用于计算延迟。
- 目标为 `std_msgs/msg/Float64MultiArray`，10 个有限值，首项为使能位 0 或 1，接着为三关节弧度。目标和可选 `cmd_vel`（Twist）均使用记录时间。可选 `grasp_hexapod/mode_status`（ModeStatus）使用 header 时间。
- 要求测量与接收时间使用同一时基，且时间为正。忽略未来测量、非有限值、格式错误、重复和乱序样本并计数。缺必需话题、类型错误、有效样本不足、12 路没有共同覆盖或关节记录跨度超过 3600 s 时，标准错误输出原因并非零退出。跨度上限用于约束 5 ms 插值网格的内存开销。

## 输出

标准输出为一个 JSON 对象。不能估计的值返回 `null`。以下时间偏移均相对 `overlap_start_ns`，可选话题可能早于共同时间窗。

- `overlap_start_ns`、`overlap_end_ns` 和 `overlap_s` 给出 12 路共同覆盖的绝对纳秒时间与持续秒数。`dropped` 按话题列出各原因的丢弃数。
- `legs` 各腿含全部有效目标与反馈样本数、断电目标数、反馈接收延迟 p95（ms）、采样率（Hz）和帧间隔（ms）。`gaps` 是间隔超过50 ms 门限的次数，不能直接等同于丢失的帧数。
- `tracking` 使用各腿在共同窗口内最长的连续使能目标段，少于 5 个目标或 5 个反馈样本时留空。每关节给出目标与反馈样本数、速度绝对值 p95 和最大值（rad/s）、估计延迟（ms）和相关系数、反馈减目标的平均误差及均方根误差（度）、补偿估计延迟后的均方根与绝对误差 p95（度）。静止、采样不足或相关性弱时不推断延迟。
- `cmd_vel` 汇总速度命令，`mode_segments` 合并相同运行代次、模式和状态的连续心跳，末段结束时刻未知。没有现场参数时不推断限幅。统计仅描述记录，不能证明执行器负载、接触、真实位移或硬件安全。

## 可选的双模拟板采集

`ros2 run grasp_hexapod_diagnostics motion_diag` 默认只向标准输出打印 quick 和 full 两份 JSON 计划，不启动 ROS 图，不创建记录。可用 `--level quick` 或 `--level full` 只查看一种计划。两者默认每个运动段 5 s、停顿 2 s，整套分别 134 s 与 246 s。`--max-speed` 取值大于 0 且至多 0.20 m/s。前进使用 linear.x，右移用 linear.y，偏航用 angular.z。

只有显式指定 `--record-new` 才启动私有模拟栈。目录必须不存在，父目录须已存在。未指定级别时录制 quick。下面的 smoke 以 0.04 m/s 短暂前进并停止，适于检验记录和分析路径。

```bash
ros2 run grasp_hexapod_diagnostics motion_diag --level smoke --record-new ./smoke_bag
# 把输出中的 namespace 作为下一条命令的实例名
ros2 run grasp_hexapod_diagnostics motion_diag_analyze ./smoke_bag --namespace /hexapod_sim/diag_example
```

进程在回环和共享内存中使用随机独立命名空间，启动本工作区安装版的两个 mock 板及禁用攀爬、对接的控制器。只在六腿新鲜反馈齐备、home 成功后进入 walk，30 Hz 发送速度。结束时保留 1.5 s 零速，并用显式 ABORT 终止 walk，故正常末条 walk 状态为 failed。输出给出实例名、目录、实际采集秒数与 14 路计数。SQLite3 包内仅含上述六腿反馈和目标、速度和模式状态。失败会中止并清理子进程，已创建的未完成记录保留，重试须另选目录。程序不接受外部栈、端口、驱动或重映射参数。仅用于本地模拟，未验证真实硬件。

## 只读标定观测

`hw_calibrate` 对已运行的单个实例做限时观测。先在独立终端加载同一工作区和 ROS 域。默认本机发现。连接默认采用 Fast DDS 共享内存的 demo 时加上 `--local-shm`。以下命令仅订阅演示数据。

```bash
source ./ros2_env.bash
ros2 run grasp_hexapod_diagnostics hw_calibrate --namespace hexapod_sim/demo --local-shm
```

`ros2 run` 在非零退出时可能向标准输出追加 `[ros2run]: Process exited with failure 1`。自动读取 JSON 时请直接调用安装版程序，并同时检查进程退出码。

```bash
"$(ros2 pkg prefix grasp_hexapod_diagnostics)/lib/grasp_hexapod_diagnostics/hw_calibrate" \
  --namespace hexapod_sim/demo --local-shm --discovery-timeout 6 --duration 3
```

发现等待和正式观测分别计时。`--discovery-timeout` 默认 6 秒，范围 0–30 秒，设为 0 直接开始观测。十路各收到一条消息后即可提前结束等待，包括 FAULT 和未检测到目标的消息。到限后即使有输入未到，也会按完整的 `--duration` 继续观测。默认两段合计最多约 9 秒，另计进程启动和退出耗时。`discovery_s` 和 `observation_s` 给出实测秒数，`discovery_timeout_s` 是等待上限，`unseen_at_start` 记录进入观测时尚未发现的话题。等待期的消息、积压的旧帧和旧测量的心跳均不计入观测。最终各路结果以正式窗口为准。

必须给出非根 `--namespace`。可指定 `--duration`（秒，默认 3，大于 0 且至多 60）和 `--tag-id`（默认 255，范围 0–586）。不接受 ROS 重映射、端口、配置文件或驱动参数。工具仅使用传感器 QoS，不启动设备、发送应用消息、调用服务或改写配置。依赖本工作区的传感器检查、启动包发现设置、视觉消息和标签算法，以及仿真包安装的静态 `stand.json`，无需 Gazebo。

- 必需的八路输入为六腿 `*_pos`、`xiaolan/perception_status` 和 `xiaolan/tag_detections`。可选输入为 `grasp_hexapod/imu` 和 `xiaolan/target`。视觉坐标系为 `camera_color_optical_frame`，IMU 使用 `imu` 或 `imu_link`，关节反馈沿用驱动的空 frame_id 和完整关节名称。
- 每路的 `valid_samples` 与 `valid_hz` 仅按正式观测窗口统计。沿用话题检查的有效频率大于 1 Hz 条件。`current_samples` 是末段连续有效样本量。`dropped` 逐项统计拒收原因，`reason` 表示当前缺失或失效原因。重复状态心跳只记入 `heartbeat`，不刷新测量时间，不恢复已失效状态。相同时间戳的 FAULT 立即使状态失效。
- 同时检查消息时间和单调时钟接收时间。关节、视觉和 IMU 的最大年龄依次为 0.30、0.25 和 0.20 秒。过期、未来、乱序、非有限、错误坐标系或错误关节名会使该路结果失效，须收到有效新帧才能恢复。状态须为 TARGET_VALID 或 NO_TARGET，并检查 RGB 和深度测量时间。必需输入失效或六腿最新时间差超过 0.20 秒时，`required_inputs_ok` 为 false 且非零退出。可选输入缺失不会单独触发失败。
- `max_stand_error_rad` 按名称计算当前 18 关节相对 Q_STAND 的最大绝对误差。`target_mean_m` 仅在有效目标状态下给出横向 x、深度 z 的均值。`imu_yaw_change_deg` 是首末航向差归一到 ±180° 的结果。`tag` 给出 x、z 的均值（米）、偏航圆均值（弧度）及样本标准差。缺失或无法计算的值为 null。

观测只反映所选窗口的输入质量，不能证明站姿合格、安装方向正确、受力稳定或实机安全。P0 示教请单独使用 `record_tag_reference`（参见源码根目录下的 `ros2/xiaolan_yolo_detection/README.md`），由操作者复核，不自动写回。
