# ROS 2 本机模拟启动包

以下命令在加载 ROS 2、工作区安装环境和 Python 依赖后使用。仅支持 `hexapod_sim` 和它的子命名空间。所有启动文件使用两块 mock 舵机板，无串口和相机设备访问。默认没有自动任务。

```bash
ros2 launch grasp_hexapod_bringup demo.launch.py namespace:=hexapod_sim/demo enable_tasks:=true
```

演示使用模拟传感器和真实算法节点。前置图像包含标签 255，深度固定 440 mm，目标框标记为 SYNTHETIC_BBOX。底摄图像来自 grasp_hexapod_control 安装的八环样本 `fixtures/full.png`。双定位与姿态输入按控制器计划生成，验证消息、状态机与监控路径，不能据此推断实机运动精度或力学性能。添加 `remote_test:=true` 使用 Joy 语义桥与遥控测试树。

## 本机发现和手动操作

默认 `local_shm:=true`，仅为启动的子进程设置 Fast DDS 共享内存配置。外部观察进程需要相同 ROS_DOMAIN_ID 和传输配置。例如在同一机器的独立终端使用以下命令，括号保证设置仅对子 shell 生效。

```bash
(
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share grasp_hexapod_bringup)/config/sim_only_fastdds.xml"
  export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
  if [ "$ROS_DISTRO" = humble ]; then export ROS_LOCALHOST_ONLY=1; else export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; fi
  ros2 topic echo --no-daemon /hexapod_sim/demo/grasp_hexapod/sim_state std_msgs/msg/String
)
```

也可以为启动文件指定 `local_shm:=false`，使用本机 ROS 发现。Python 观察程序可在 `rclpy.init()` 前将 `grasp_hexapod_bringup.common.local_environment(True)` 合入该进程环境。

- `lora/command` 接收 std_msgs/String，例如 `CMD,HEX,RECOVER,NOW`。按行为树当前阶段发送 DEPLOY、HOIST_DONE 和 HOME。RELEASE 为释放任务。PAUSE、RESUME、ABORT 为暂停、恢复和中止。
- `grasp_hexapod/sim_state` 每 0.2 秒发布 std_msgs/String JSON。字段为 landed、encoder、rtk_ok、front、dock、can_lock、mode、run、status 和 message。
- `grasp_hexapod/sim_inject` 是 grasp_hexapod_msgs/srv/SimInject。action 支持 landed、not_landed、encoder_off、encoder_on、rtk_bad、rtk_ok、front_off、front_on、dock_off、dock_on 和 lock。仅在新鲜的 dock:aligned 阶段手动发送 lock，每个动作编号只允许一次。

## 分段运行

- `full_chain.launch.py` 为双 mock 板、控制器、健康节点和主链或遥控树。可选 `start_perception:=true`、`start_rtk_imu_navigation:=true`，需要外部模拟输入。
- `phase1_visual.launch.py` 和 `phase1_visual_bench.launch.py` 使用 home、spin_search、approach 顺序。前者可选 `start_perception:=true` 启动检测器，后者可选 `start_depth:=true`，消费外部框和图像。
- `full_mission.launch.py` 仅当 `start_sequence:=true` 时执行。有模拟攀爬或对接的顺序必须额外传 `use_sim_fixture:=true`，复用演示输入。可通过 `home_before_dock:=true` 在 climb 和 dock 之间增加 home。通过 `stop_after` 在首次完成指定模式后停止。
- `demo.launch.py start_sequence:=true` 使用同一完整顺序，不启用行为树。此选项和 `enable_tasks:=true`、`remote_test:=true` 互斥。

## 外部模拟图像检测

`full_chain.launch.py`、`full_mission.launch.py` 和 `phase1_visual.launch.py` 支持 `detector_backend`，可选 `cpu`（默认）、`cuda`、`tensorrt` 或 `tensorrt_native`。使用非默认参数需开启 `start_perception:=true`，并保持 `full_mission` 的 `use_sim_fixture:=false`。合成场景自带模拟目标框，请将演示实例与模型推理实例分开，避免框输出混入同一话题。合成图像无法验证模型在现场的准确率。以下示例等待同一实例下的外部模拟输入，不启动任务、相机或串口设备。

```bash
source ./ros2_env.bash
ros2 launch grasp_hexapod_bringup full_chain.launch.py namespace:=hexapod_sim/vision start_perception:=true detector_backend:=tensorrt engine_cache_dir:="$PWD/.venv/engines"
```

上例的 `tensorrt` 使用 ONNX Runtime 的 TensorRT 执行提供程序。`cpu` 和 `cuda` 也使用 ONNX Runtime。两种 TensorRT 后端均需本机 Python 绑定和显式绝对缓存路径。缓存目录须归当前用户所有，禁止软链接、组内或其他用户写入。外部图像、内参和 TF 须匹配实例的域和传输设置。

`tensorrt_native` 直接加载目标设备 0 的本地引擎。按源码根目录下 `docs/jetson.md` 的“原生 TensorRT 检测”一节准备 TensorRT 10.3 和 `cuda-python==12.6.2.post1`，在本机对安装包的 `best.onnx` 离线构建一次。已有引擎时略过构建命令，重复构建会拒绝覆盖。缓存根和原生子目录须为 `0700`，`best.plan` 为 `0600`。勿加载跨设备或来源不明的文件。

```bash
source ./ros2_env.bash
ros2 run xiaolan_yolo_detection build_detector_engine --engine-cache-dir "$PWD/.venv/engines"
```

独立启动 `xiaolan_yolo.launch.py` 时参数名为 `backend:=tensorrt_native`，缓存参数仍为 `engine_cache_dir`。两种检测入口选一种即可。

### 双终端原生检测与分割

先按源码根目录下 `docs/jetson.md` 的“原生 TensorRT 检测”和“导出 TensorRT 分割引擎”两节离线构建检测和分割引擎。两条路径均用固定输入和 CUDA Graphs，预热会检查零图回放结果。载入或图执行失败时不切换后端。以下两个终端均在同一台机器的工程根目录打开，与外部模拟输入使用同一 `ROS_DOMAIN_ID`、`hexapod_sim/vision` 命名空间和 Fast DDS 共享内存配置。示例只等待输入，不执行任务或启动硬件。

**终端一** 启动双模拟板和检测链，默认对其子进程设置本机共享内存。

```bash
source ./ros2_env.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ros2 launch grasp_hexapod_bringup full_chain.launch.py namespace:=hexapod_sim/vision start_perception:=true detector_backend:=tensorrt_native engine_cache_dir:="$PWD/.venv/engines" enable_tasks:=false
```

**终端二** 显式匹配共享内存配置，再启动分割。外部模拟图像发布进程也需匹配此配置。

```bash
source ./ros2_env.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share grasp_hexapod_bringup)/config/sim_only_fastdds.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
ros2 launch hexapod_perception perception.launch.py namespace:=hexapod_sim/vision output_frame:=camera_color_optical_frame model_path:="$PWD/.venv/seg-export/xiaolan.engine" trust_model:=true device:=cuda:0 segmentation_backend:=tensorrt_native
```

默认分割引擎可接收 640×480 和 848×480 图像。输入固定为 848×480 时，也可用源码根目录下 `docs/jetson.md` 的“导出 TensorRT 分割引擎”一节中的 `--tensorrt --for-848` 导出 384 行引擎，在终端二指定 `model_path:="$PWD/.venv/models/xiaolan_4class_848.engine"`。该引擎只接收 848×480 图像。补边不同可能影响识别结果，需用实际场景验证。

引擎须为当前用户拥有的本机绝对实路径，目录 `0700`、文件 `0600`，禁止软链接。示例使用彩色光学坐标系，换用其他输出系需提供采样时刻有效的 TF。

ROS 2 模拟对接对齐后进入 `planning_descent`，保持起点并以每次更新 4 ms 的软预算分段规划。整条轨迹通过检查后再稳定等待 0.5 s。

## 单独长验收

```bash
ros2 run grasp_hexapod_bringup mission_acceptance --smoke
ros2 run grasp_hexapod_bringup mission_acceptance
ros2 run grasp_hexapod_bringup mission_acceptance --seven-modes
```

每次生成独立模拟命名空间，四个驱动仅连接本次创建的 PTY。第一条命令测试启动和坏帧保护，第二条执行回收、释放和异常中止，第三条验证七模式服务。长验收主动向模拟控制器发送对齐前锁紧和对齐后锁紧事件，以检查控制器本身的拒绝逻辑。常规演示不会自动锁紧。
