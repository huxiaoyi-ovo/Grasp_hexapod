# ROS 2 六足仿真和记录回放

先在仓库根目录加载 ROS 2 和安装工作区环境。使用独立的本地 ROS 域。以下示例适用于已安装本包、控制核心和模型的环境。

```bash
export ROS_DOMAIN_ID=96
source ./ros2_env.bash
ros2 launch grasp_hexapod_simulation gazebo.launch.py
ros2 launch grasp_hexapod_simulation isaac_replay.launch.py trace:=/absolute/path/servo_walk_trace.csv
```

两个入口默认都无窗口。子进程使用本机发现，Humble 设置 `ROS_LOCALHOST_ONLY=1`，Jazzy 设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。添加 `rviz:=true` 可显示相对 `base_link` 的关节姿态，需另装 RViz 2。默认命名空间分别为 `/hexapod_sim/gazebo` 和 `/hexapod_sim/isaac`。并行运行时请用 `namespace:=hexapod_sim/instance` 分开实例，名称仅用 ASCII 字母、下划线和非首位数字，例如 `namespace:=hexapod_sim/a`。启动文件拒绝继承话题重映射，节点校验实际命名空间和话题解析结果。

两种数据源都只发布 `joint_states`。启动文件还用原始安装版 URDF 启动 robot_state_publisher，在同一命名空间发布 `robot_description`、`tf` 和 `tf_static`。不发布全局时钟，不调用控制、夹爪或板卡接口。ROS 消息使用本机 ROS 时间戳。所有关节角均为原 URDF 坐标下的弧度。顺序按控制核心的 lb、lf、lm、rb、rf、rm，每腿依次为 thigh、knee、ankle。

## Gazebo Harmonic

仅此入口依赖 Gazebo Harmonic 的 `gz`、Python `gz.transport13`、`gz.msgs10`、NumPy 和 SciPy。内置桥在私有随机 `GZ_PARTITION` 内使用回环地址，直接连接 Gazebo Transport。单关节写入仅存在于该分区。模型使用已安装的本地网格，无 Fuel 资源。服务端只运行临时世界，退出时回收进程和临时目录。

构建时从 C++ 控制核心导出站姿。运行时将站姿并入临时模型的关节原点，同步平移上下限，反馈时加回各关节站姿角。启动高度由碰撞网格顶点确定，最低点离地 0.5 mm。物理步长 0.5 ms，位置 PD 为 100 和 0.8，保留 URDF 力矩和速度限制。没有地形任务和接触判定。

只有显式指定 `enable_commands:=true` 才会订阅同一命名空间下的 `joint_commands`。消息为 `sensor_msgs/msg/JointState`，必须完整提供 18 个不重复的关节名及对应有限、限位内的绝对位置，速度和力矩数组留空。时间戳须非零、单调递增，不能来自未来，年龄至多 200 ms。无效消息丢弃，Gazebo 保留上个目标。

## Isaac Gym CSV 离线回放

自行提供 43 列舵机 CSV 记录。回放不启动 Isaac Gym 或 PhysX，也不需要 Gazebo。首行依次是 `frame,time_s,stage,vx,vy,vz,wz`、18 个 `target_<完整关节名>`、18 个 `actual_<完整关节名>`。先检查整份记录。帧号从零连续递增，时间等于原记录的帧号乘固定周期，允许的阶段为 initialize、forward、settle、right、rotate。拒绝非有限数、越界角、空记录、缺列和错序。在第一帧前等待 robot_state_publisher 和外部观察者订阅，最长等待 8 秒。无观察者也会到时开始。只按原时间间隔发布 `actual_`，结束后退出。

## 安装版检查

```bash
colcon test --packages-select grasp_hexapod_simulation --return-code-on-test-failure
HEXAPOD_GAZEBO_SMOKE=1 python3 -m pytest -s -q ros2/grasp_hexapod_simulation/test/test_installed.py
```

常规检查包含安装版 31 帧合成 CSV 回放。第二条显式启用临时世界、默认只读和可选指令测试。测试检查命名空间、关节顺序、零戳拒绝、响应方向与清理，并输出实际观测值。

指令有响应无法证明精确跟踪、足底受力、稳定性或实机安全。
