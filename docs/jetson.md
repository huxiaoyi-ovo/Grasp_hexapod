# Jetson 可选推理和测量

从[主说明](../README.md)完成构建后，在目标设备的工作区根目录执行。基础演示使用合成图像和目标框，无需 GPU 引擎。下列命令依赖本机匹配的驱动、CUDA、TensorRT 和已核验的模型，不能据此认定任意设备已具备这些条件。

## 选择推理后端

检测默认用 ONNX Runtime 的 CPU 后端。选用 `cuda` 或 `tensorrt` 需要相应提供程序。`tensorrt` 的运行时缓存与原生 `tensorrt_native` 的 `best.plan` 不能互换。分割默认接收外部掩膜，加载可信模型需要显式开启 `trust_model`。模型输出应留在专用测试实例，不要与行为树的合成目标框混用。

## 原生 TensorRT 检测

原生检测要求 TensorRT 10.3 和 [NVIDIA CUDA Python](https://github.com/NVIDIA/cuda-python) 的 `cuda-python==12.6.2.post1`。在目标设备上按需安装一次绑定，再用本机 `trtexec` 离线构建。构建器核对当前安装包的 `best.onnx` 摘要，使用设备 0，已有同名引擎时拒绝覆盖。

```bash
python3 -m pip install --target "$PWD/.venv/ros2" --no-deps cuda-python==12.6.2.post1
source ./ros2_env.bash
ros2 run xiaolan_yolo_detection build_detector_engine --engine-cache-dir "$PWD/.venv/engines"
```

缓存根目录和原生引擎子目录权限须为 `0700`，`best.plan` 为 `0600`，均归当前用户所有，禁止软链接。仅加载本机可信构建的引擎，勿跨设备复制或接受未知来源的文件。原生后端启动时只读已有引擎，加载失败即停止。

以下独立入口等待外部模拟图像，不启动任务、相机或串口。总入口使用 `detector_backend:=tensorrt_native`，同样指定缓存目录。

```bash
source ./ros2_env.bash
ros2 launch xiaolan_yolo_detection xiaolan_yolo.launch.py namespace:=hexapod_sim/vision backend:=tensorrt_native engine_cache_dir:="$PWD/.venv/engines"
```

## RGB-D 分割

`perception.launch.py` 默认 `segmentation_backend:=auto`，未指定模型时接收外部掩膜。指定可信的 `.pt` 或 `.engine` 时沿用 Ultralytics。仅从可信本地权重重建分割模型，需 PyTorch 和 `ultralytics==8.3.235`。下列命令先检查绑定的源文件摘要、561 个张量和 CPU 前向计算，再写入全新文件。加载 .pt 可能执行代码，只能对已审查的产物开启 `trust_model`。

```bash
source ./ros2_env.bash
weights=ros2/hexapod_perception/models/xiaolan_unified_seg.pt
ros2 run hexapod_perception rebuild_segmentation "$weights" --verify-only
ros2 run hexapod_perception rebuild_segmentation "$weights" "$PWD/.venv/xiaolan_seg.pt"
ros2 launch hexapod_perception perception.launch.py namespace:=hexapod_sim/vision model_path:="$PWD/.venv/xiaolan_seg.pt" trust_model:=true
```

### 导出 TensorRT 分割引擎

离线导出时在目标 Jetson 上准备匹配的 PyTorch、torchvision、NumPy、[NVIDIA TensorRT 10.3](https://github.com/NVIDIA/TensorRT/tree/release/10.3) 及 Python 绑定和 `ultralytics==8.3.235`。仅为导出命令添加 ONNX 依赖。以下命令从锁定的源权重重新校验和重建可信的 `.pt`，再导出静态 FP16 引擎。使用全新私有目录，同名 `.pt`、`.onnx`、`.engine` 均不覆盖。

```bash
source ./ros2_env.bash
weights=ros2/hexapod_perception/models/xiaolan_unified_seg.pt
python3 -m pip install --no-deps --target "$PWD/.venv/onnx-export" onnx==1.16.2 protobuf==4.25.8
mkdir -m 0700 "$PWD/.venv/seg-export" &&
  PYTHONPATH="$PWD/.venv/onnx-export:$PYTHONPATH" ros2 run hexapod_perception rebuild_segmentation --tensorrt "$weights" "$PWD/.venv/seg-export/xiaolan.pt"
```

核对产物后再运行。引擎文件和所在目录必须归当前用户所有，禁止软链接和组内或其他用户写入。引擎与检测缓存应在目标设备本地生成，勿跨设备复用。

```bash
source ./ros2_env.bash
ros2 launch hexapod_perception perception.launch.py namespace:=hexapod_sim/vision model_path:="$PWD/.venv/seg-export/xiaolan.engine" trust_model:=true device:=cuda:0
```

此入口等待同一实例下的模拟对齐 RGB-D、彩色相机内参和有效 TF。默认 `--tensorrt` 导出高 480、宽 640 的静态引擎，接受 640×480 或 848×480 图像。固定使用 848×480 的实例还可选 `--for-848`，导出高 384、宽 640 的专用引擎，仅接受 848×480 输入。准备好上述导出依赖后，在新的或已有的本人私有目录中执行。

```bash
source ./ros2_env.bash
weights=ros2/hexapod_perception/models/xiaolan_unified_seg.pt
mkdir -p -m 0700 "$PWD/.venv/models" &&
  PYTHONPATH="$PWD/.venv/onnx-export:$PYTHONPATH" ros2 run hexapod_perception rebuild_segmentation --tensorrt --for-848 "$weights" "$PWD/.venv/models/xiaolan_4class_848.pt"
```

在启动命令中指定 `model_path:="$PWD/.venv/models/xiaolan_4class_848.engine"`。两种引擎后端均核对元数据和实际绑定。848×480 图像缩放到 640×362，默认引擎上下各补 59 行，专用引擎各补 11 行。还原掩膜前会裁去补边。补边差异可能影响识别结果，专用引擎需用实际场景验证。

## 原生检测与分割联用

两条原生路径共用 TensorRT 10.3、`cuda-python==12.6.2.post1` 和 CUDA Graphs。检测固定输入为 416×416，分割按所选引擎固定为 640×480 或 640×384。各节点在启动时核对输入输出、预热并逐值比较零图回放结果。启动校验失败时拒绝启用原生后端。运行时 CUDA 执行出错会清理 GPU 资源并停止使用该图，不自动降级。

原生检测按 15 Hz 的长期预算运行，预留一帧应对到达抖动。有额度时收到图像即检测，高频输入只保留最新一帧待检测。原生分割收到同戳彩色图、深度图和内参后立即处理，也支持零时间戳静态内参。20 ms 定时器继续处理相近时间戳和断流。过载时可能丢帧。

原生分割使用 `segmentation_backend:=tensorrt_native trust_model:=true device:=cuda:0`，运行时无需加载 PyTorch、Ultralytics 或导出专用的 ONNX 依赖。请给出本机可信 `.engine` 的绝对真实路径。目录须为 `0700`，文件须为 `0600`，均归当前用户所有且无软链接。详见[双终端原生检测与分割](../ros2/grasp_hexapod_bringup/README.md#双终端原生检测与分割)。

在 Linux aarch64 上，CUDA 设备 0 为计算能力 8.7 的集成 GPU 且同时支持主机内存映射和统一寻址时，两条原生路径默认使用映射缓冲区。零拷贝只涉及 TensorRT 输入输出缓冲区。启动前设置 `export HEXAPOD_TRT_ZERO_COPY=0` 可切回显式拷贝，`unset HEXAPOD_TRT_ZERO_COPY` 恢复按设备能力选择。

原生分割的 `inference_ms` 仅计同步调用 `graph.infer` 的耗时，不含图像预处理和掩膜后处理。`NO_SEGMENT` 也表示完成一次推理，带本帧 `source_stamp_ns` 和调用耗时。断流、输入错误和结果过期均不沿用旧耗时。整帧端到端延迟从彩色图时间戳算到测量节点收到结果，包含排队、传输及前后处理。

模型分割仅在小蓝置信度为有限数且在 [0.5, 1] 内时采用其位置候选。对小蓝和板面分别检查已解码 AprilTag 四边形的并集。覆盖候选掩膜至少 2/3 时排除该候选，保留标签外围像素占比超过 1/3 的候选供后续几何检查。外部掩膜沿用原处理流程。

模型分割对小蓝位置要求置信度为有限值且在 [0.5, 1] 内。已解码 AprilTag 四边形并集覆盖候选掩膜至少 2/3 时会排除对应小蓝或板面候选。贴边残缺的标签可能无法解码，仍可能误报。板面位置和位姿分别查看 `board_position_valid` 与 `board_valid`，不得以位置有效标志直接驱动动作。

## 模拟负载复测

在已构建的 Jetson Humble 工程根目录打开 Bash。需安装 `psutil` 和 `tegrastats`，确保本机域 95 空闲。采样进程使用本机 Fast DDS 共享内存、双模拟舵机板和四个自建伪终端。合成前视为 848×480、15 Hz、恒定深度 440 mm，底视为 1280×720、10 Hz。双原生模型在隔离命名空间并行推理，输出不驱动任务。

[采样工具](../ros2/grasp_hexapod_bringup/tools/jetson_profile.py)仅接受当前用户所有、真实路径与 SHA-256 均匹配的本机可信引擎。不同设备重建的引擎可能不匹配，不能直接套用本次复测。

| 工程内路径 | SHA-256 |
| --- | --- |
| `.venv/engines/native-ee628ba04254f7db-10.3.0-sm87-fp16/best.plan` | `5e8be89129988e8385af8274953a4e84c0a84b44caefcf574b6684a7f6ab7406` |
| `.venv/models/xiaolan_4class_848.engine` | `783be626507d37df37a6eca15f239b8b614030907e13f220c9145691d251bdd2` |

每次选一个场景。`fixed` 与 `variable` 分别以固定或变化亮度执行回收、释放和中止，`walk20` 保持行走 20 秒，`entry20` 重复进入攀爬准备并切回 `home` 20 次。输出路径必须是新文件。

```bash
source ./ros2_env.bash
mkdir -p log/acceptance
tools=ros2/grasp_hexapod_bringup/tools
scenario=variable
out="log/acceptance/bench_${scenario}_$(date +%Y%m%d_%H%M%S).jsonl"
python3 -B "$tools/jetson_profile.py" --scenario "$scenario" --output "$out" &&
  python3 -B "$tools/profile_summary.py" "$out"
```

已有日志可在无 ROS 的机器上用 `python3 -B ros2/grasp_hexapod_bringup/tools/profile_summary.py log/acceptance/bench_*.jsonl` 复算。主窗口按输入时间戳匹配返回。`processed` 统计正常完成推理的帧，含空结果。`ontime` 统计延迟非负且小于 250 ms 的匹配返回，单凭及时返回无法确认推理成功。`vision_warnings` 按回调时间统计整轮就绪前后的异常，含无戳超时。

工具只允许已匹配固定摘要的两份引擎，通用构建命令不保证产生相同字节。可在执行采样命令前用 `export HEXAPOD_TRT_ZERO_COPY=0` 做显式拷贝对照，切换时须改用新日志名。保持模型、输入、域及并行负载一致，再比较推理时间与整帧时间。

资源按启动、就绪等待和任务阶段汇总。控制间隔分别取 DDS 发布、接收和取消息三个直接时间戳。入口主窗口包含主动切回 `home` 的间隔，带有抢占源戳的记录可分开查看 `home_crossing_ms` 与 `continuous_control_ms`。没有匹配证据时不应按间隔长短自行删点。测量结果不能保证硬实时或实机安全。

## Humble 可选 MCAP 插件

优先使用系统的 rosbag2 MCAP 存储插件。若 Humble 环境另有与本机架构、发行版相符的可信私有插件，可将其完整前缀放在 `.venv/mcap/opt/ros/humble`，重新加载 `source ./ros2_env.bash`。脚本检查 `mcap_vendor` 和 `rosbag2_storage_mcap` 的库与 ament 索引，仅把合格目录追加到查找路径。文件缺失、路径含软链接或所有权不符时会跳过私有插件。Jazzy 不加载这份私有前缀。

工作区不分发插件。使用 `motion_diag_analyze` 只读分析 MCAP 时需要插件，默认 SQLite3 记录无需安装它。
