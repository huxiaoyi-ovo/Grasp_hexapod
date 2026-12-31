# Grasp Hexapod · ROS 2 六足机器人

这个工作区包含 14 个 ROS 2 包，可在 Linux 上用 Jazzy 或 Humble 构建。先用双模拟舵机板、合成相机和定位输入检查行为树与控制流程。**基础演示不访问实体相机、串口或舵机，也不需要 GPU。**

## 快速开始

所有命令在仓库根目录的新 Bash 中执行。首次使用请先完成[环境准备与构建](#环境准备与构建)。如果已在当前目录构建，直接启动只读演示。

```bash
source ./ros2_env.bash
ros2 launch grasp_hexapod_dashboard dashboard.launch.py namespace:=hexapod_sim/demo start_demo:=true
```

打开[本机看板](http://127.0.0.1:8080/)。等待六腿反馈、传感器状态及前视和底视画面更新。只读模式不会自动发起任务。点击操作前，先用 Ctrl+C 关闭只读实例，等进程退出，再在同一终端启动可操作的模拟实例。

```bash
ros2 launch grasp_hexapod_dashboard dashboard.launch.py namespace:=hexapod_sim/demo start_demo:=true enable_controls:=true
```

按看板当前阶段提示操作。模拟锁紧需先达到新鲜的对齐状态。操作显示“已受理”时，继续等模式服务和行为树给出终态。结束前先中止运行中的任务并确认状态，再按 Ctrl+C 等待退出。行为树关闭时会尝试中止自身任务，通信中断时无法保证送达。详见[看板操作](ros2/grasp_hexapod_dashboard/README.md)。

## 环境准备与构建

1. 安装对应发行版的 ROS 2、colcon、ament、Fast DDS、CMake、C++17 编译器、Eigen3、yaml-cpp、OpenCV 开发库和各包 `package.xml` 声明的依赖。使用系统 Python 3，准备 pip、NumPy、PyYAML、pydot 和包含 `cv2.aruco` 的 OpenCV。
2. 一个终端只加载一个发行版。若本机只安装了一个支持的发行版，环境脚本可自动识别。若两者并存，先执行下列命令中的一条。为两个发行版分别准备全新的工作区，避免复用构建缓存和安装目录。

```bash
source /opt/ros/jazzy/setup.bash
# Humble 终端改用下一行
# source /opt/ros/humble/setup.bash
```

3. 在全新工作区安装[固定版本的 Python 依赖](ros2/requirements.txt)，包括 py_trees 和 pyserial。这里使用项目私有目录，已有相同依赖时无需反复安装。已配置 rosdep 时可用 `rosdep check --from-paths ros2 --ignore-src` 检查系统依赖。

```bash
mkdir -p .venv/ros2
touch .venv/COLCON_IGNORE
/usr/bin/python3 -m pip install --target .venv/ros2 --no-deps -r ros2/requirements.txt
source ./ros2_env.bash
/usr/bin/python3 -c 'import cv2, numpy, pydot, py_trees, serial, yaml; print(cv2.aruco)'
```

4. 构建并重新加载环境。`colcon list` 应列出 14 个包。编译成功时最后会列出构建完成的包数，首次构建前以及每次另开 Bash 时都要加载环境。

```bash
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon list --base-paths ros2
colcon build --base-paths ros2 --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPython3_EXECUTABLE=/usr/bin/python3
source ./ros2_env.bash
ros2 pkg prefix grasp_hexapod_bringup
```

**按用途增加依赖**

- 测试需要 pytest、GTest、launch_testing 及其 ament 集成。记录、分析和相应测试需要 rosbag2_py 与 SQLite3 存储插件。MCAP 为可选插件。
- CPU 检测和检测回归需要与 Python、平台及 NumPy 兼容的 onnxruntime。演示自带合成目标框，无需启动检测器。分割默认接收外部掩膜。可信权重重建、GPU 推理以及性能测量见 [Jetson 使用说明](docs/jetson.md)。
- RViz、Gazebo Harmonic、厂商相机驱动按需安装。Gazebo 桥还需要匹配的 Python 绑定与 SciPy。

## 无界面运行与验收

### 演示

没有浏览器时可单独运行模拟栈。下列命令等待任务输入，外部观察和模拟注入步骤见[启动包说明](ros2/grasp_hexapod_bringup/README.md#本机发现和手动操作)。

```bash
source ./ros2_env.bash
ros2 launch grasp_hexapod_bringup demo.launch.py namespace:=hexapod_sim/demo enable_tasks:=true
```

需要自动执行模拟顺序时，将 `enable_tasks:=true` 换成 `start_sequence:=true`。不要同时运行两个相同命名空间的实例。只看姿态时可单独运行 `ros2 launch grasp_hexapod_control preview.launch.py`，加上 `demo_walk:=true rviz:=true` 可显示行走预览。预览使用理想关节反馈。

### 回归与七模式检查

先停止其他演示，选择本机空闲 ROS 域。下列命令逐条运行。离线测量工具测试读取合成事件，既不启动 ROS 也不需要 Jetson。

```bash
source ./ros2_env.bash
colcon test --base-paths ros2 --executor sequential --return-code-on-test-failure
colcon test-result --verbose
python3 -B -m pytest -q ros2/grasp_hexapod_bringup/tools/test_profile_summary.py
```

检查失败和错误数均为零，并核对可选测试的跳过原因。Gazebo 的显式测试见[安装版检查](ros2/grasp_hexapod_simulation/README.md#安装版检查)。完整任务验收另起私有实例，驱动只连接本次创建的四组 Linux 伪终端。先做启动检查，再按需执行较长的验证。

```bash
ros2 run grasp_hexapod_bringup mission_acceptance --smoke
ros2 run grasp_hexapod_bringup mission_acceptance --seven-modes
ros2 run grasp_hexapod_bringup mission_acceptance
```

- 启动检查验证传感器、反馈、目标、导航及错误校验帧拒绝。
- 七模式检查覆盖 `home`、`release`、`walk`、`spin_search`、`approach`、`climb` 和 `dock`。行走由归位抢占，对接会测试拒绝过早锁紧。
- 任务验收检查回收、释放和主动中止。中止阶段预期出现 `FAILED`，还需看到相应 `PASS`、子进程正常清理和命令零退出。不能仅凭单条状态判断验收通过。

## 目录与入口

包源码、配置、测试和模型均位于 [ros2/](ros2/)。[环境脚本](ros2_env.bash)只设置当前 Bash。构建、安装与日志目录分别为 `build/`、`install/` 和 `log/`。

| 包 | 用途和主要入口 |
| --- | --- |
| [grasp_hexapod_bringup](ros2/grasp_hexapod_bringup/README.md) | 模拟实例、阶段启动与整链验收，见 `demo.launch.py` 和 `mission_acceptance` |
| [grasp_hexapod_dashboard](ros2/grasp_hexapod_dashboard/README.md) | 本机看板、双路预览和受限模拟操作，见 `dashboard.launch.py` |
| [grasp_hexapod_bt](ros2/grasp_hexapod_bt/) | py_trees 任务树、状态监控和遥控桥，见 `bt.launch.py`、`joystick.launch.py` |
| [grasp_hexapod_bt_control](ros2/grasp_hexapod_bt_control/) | 反馈调度、模式服务、导航监测、接近与对接，见 `control_only.launch.py` |
| [grasp_hexapod_control](ros2/grasp_hexapod_control/) | C++ 运动学、轨迹与环检测、控制配置及 `preview.launch.py` |
| [grasp_hexapod_description](ros2/grasp_hexapod_description/) | URDF、网格、纹理与关节名称 |
| [grasp_hexapod_servo](ros2/grasp_hexapod_servo/) | 双板驱动和夹爪接口，`servo_two_boards.launch.py` 默认使用模拟板 |
| [grasp_hexapod_sensors](ros2/grasp_hexapod_sensors/README.md) | 健康监测、串口协议、双 RTK 与 IMU 导航、相机入口 |
| [xiaolan_yolo_detection](ros2/xiaolan_yolo_detection/README.md) | 目标检测、三维位置、AprilTag 与只读示教，见 `xiaolan_yolo.launch.py` |
| [hexapod_perception](ros2/hexapod_perception/) | 对齐 RGB-D 掩膜分割、板面与小蓝位姿，见 `perception.launch.py` |
| [grasp_hexapod_simulation](ros2/grasp_hexapod_simulation/README.md) | 隔离的 Gazebo 桥和 CSV 关节回放 |
| [grasp_hexapod_diagnostics](ros2/grasp_hexapod_diagnostics/README.md) | `hw_calibrate` 只读观测、`motion_diag` 模拟录制和离线分析 |
| [grasp_hexapod_msgs](ros2/grasp_hexapod_msgs/) | 7 个消息和 3 个服务的定义及序列化测试 |
| [grasp_hexapod_runtime](ros2/grasp_hexapod_runtime/) | Python 节点共用的执行与退出清理流程 |

## 运行边界

以下名称相对当前实例。控制器接受 `grasp_hexapod/switch_mode` 服务请求后，等动作成功、失败、中止或被抢占再回复，拒绝的请求会直接返回。可通过 `grasp_hexapod/mode_status` 观察进度。`grasp_hexapod/hold_motion` 的 `PAUSE`、`RESUME` 和 `ABORT` 分别用于暂停、恢复和中止。主链手动模式与 Joy 遥控测试链互斥。

控制器等待六腿新反馈到齐，以 30 Hz 节拍发目标，迟到不追帧。反馈故障后需重新 `home`。行走需要连续的 `cmd_vel`，默认断流超过 0.2 秒会失败。软件调度不保证硬实时。

`climb` 与 `dock` 限 `/hexapod_sim` 及其子空间，控制节点默认关闭两项。显式启用模拟攀爬时，节点在启动期读取[左侧前攀配置](ros2/grasp_hexapod_control/config/climb_front_v16_7.json)。缺失或无效会导致启动失败。每次任务独立复制配置并检查当前反馈与监测输入，更新配置后需重新构建安装并重启节点。模拟对接必须先对齐再确认锁紧。

配置中的轨迹来源和证据字段只记录数据出处，运行时无需额外目录。模拟串口测试只连接自建的伪终端。真实串口、相机与定位必须和模拟实例分开。只读串口轮询也会访问设备。实机导航缺少经核验的安装标定、定位原点、外参或天线坐标时会拒绝启动，不发布位姿。不能只改 YAML 中的 `installation_calibrated` 标志，也不能用模拟值替代实测。**本说明不授权实机操作。** 合成图像、关节回放和仿真结果无法证明真实接触、承载、锁紧或运动安全。

## 常见排查

- **找不到包或加载了旧构建**　用 `ros2 pkg prefix grasp_hexapod_control` 核对安装目录。另开干净终端，只加载目标发行版和当前工作区。切换发行版或更换工作区路径时用新构建目录。
- **看板无画面或无状态**　用 `127.0.0.1` 访问，检查端口、命名空间、域和传输设置。脚本保留已设置的 `ROS_DOMAIN_ID`，默认 92。启动包默认给子进程使用本机 Fast DDS 共享内存。外部节点需匹配这一设置。
- **看板按钮不可用**　只读启动不会开放操作。可操作实例也会根据阶段和输入新鲜度限制按钮，先核对行为树状态和模拟传感器。
- **图像模块导入失败**　检查当前 Python 与 ROS 2 使用的解释器是否一致，确认 OpenCV 提供 `aruco`。运行模型检测时再检查 `onnxruntime` 的架构和执行提供程序。
