# ROS 2 相机驱动入口

加载 ROS 2 和安装环境后，`ros2 launch grasp_hexapod_sensors cameras.launch.py` 默认不启动任何节点，也不查找厂商包。仅在明确授权的硬件环境按需启动。两路可同时选择。命名空间必须独立，不可为根、`/hexapod_sim`、`/grasp_hexapod_preview` 或它们的子空间。入口拒绝继承重映射，不启动控制器、舵机或感知算法。

```bash
ros2 launch grasp_hexapod_sensors cameras.launch.py --show-args
```

- 前置需可选的 [orbbec_camera v2 启动文件](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/launch/gemini_330_series.launch.py)。彩色和深度均为 848×480、15 Hz，帧同步，默认深度对齐，关闭点云和软件去噪。预期在实例下有 `camera/color/image_raw`、`camera/depth/image_raw`、对应的 `camera_info`、`tf` 和 `tf_static`。使用稀疏对齐时，给相机入口传 `depth_registration:=false`，另在同一命名空间启动 `xiaolan_yolo_detection xiaolan_yolo.launch.py` 并传 `sparse:=true`。先核对深度与彩色光学坐标系的 TF。
- 底部需可选的 [usb_cam ROS 2 驱动及其 YUYV 转换](https://github.com/ros-drivers/usb_cam/blob/ros2/include/usb_cam/formats/yuyv.hpp)。允许 `/dev/videoN` 或 `/dev/cam_dock`，校验 V4L2 字符设备，仍须人工确认设备归属。使用 mmap、1280×720、10 Hz、`yuyv2rgb`，预期 `dock_camera/image_raw` 编码为 rgb8，并发布 `dock_camera/camera_info`。沿用安装版 `grasp_hexapod_control/config/dock_camera.yaml` 和 `dock_camera_optical_frame`。

验证仅覆盖启动参数和模拟驱动解析。实际设备、分辨率协商、图像编码、时延、TF、相机安装外参与标定精度尚未验证。

## 串口读取与断流

`sensors.launch.py` 默认只启动健康监控。编码器、LoRa、GPS 和 IMU 节点各有启动参数 `event_driven_read`，需在单独启动节点时设置。模拟实例仅接受调用方自建且配对的 Linux PTY，默认开启事件读取。硬件默认关闭该选项，沿用 5 ms 轮询。切换读取方式不改变设备授权、查询频率和超时规则。

事件读取时，每个端口的监听线程只等待可读或故障事件。ROS 执行器负责非阻塞读取、解析与发布。仅当通知尚未领取时，才每隔 20 ms 再触发同一通知。领取后等本次处理完成再监听。

端口仍打开但没有新数据时，原有时效检查继续生效，例如编码器超过 `max_age_s`（默认 0.2 s）后报告无效并撤销落地确认。端口挂断或读写失败时停止读取并关闭端口，不自动重连。

## 导航标定

模拟定位仅用于独立的模拟命名空间。实机使用的 [导航配置](config/navigation_rtk_imu.yaml) 必须经过安装标定和人工复核，缺少标定确认、定位原点、外参或天线位置时会拒绝启动，不发布位姿。单独设置 `installation_calibrated: true` 无法替代测量。参见源码根目录下 `README.md` 中的“运行边界”。
