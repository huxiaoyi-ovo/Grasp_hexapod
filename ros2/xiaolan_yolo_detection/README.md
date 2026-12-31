# ROS 2 AprilTag 参考位姿示教

`record_tag_reference` 只订阅当前命名空间的 `xiaolan/tag_detections`，类型为 `xiaolan_yolo_detection/msg/TagDetection`。不启动相机、发送动作、写入文件或更改控制器参数。可用已录制并按当前时间戳重放的检测结果，或在已授权的静止观测环境使用。在同一域、同一命名空间的两个终端分别启动检测和采集。若已有标签检测节点，仅运行第二条命令，避免重复发布。

```bash
ros2 launch xiaolan_yolo_detection xiaolan_yolo.launch.py namespace:=hexapod_sim/demo detector:=false target:=false tag:=true
ros2 run xiaolan_yolo_detection record_tag_reference --ros-args -r __ns:=/hexapod_sim/demo
```

默认选 ID 255、`camera_color_optical_frame`、30 个有效样本，最多等待 30 s。可分别通过 ROS 参数 `tag_id`、`frame`、`samples` 和 `timeout_s` 覆盖。要求非零、严格递增、无未来时间戳，默认 `max_age_s` 为 0.25。丢弃重投影误差不在 0–2 像素、非有限位姿、非正深度和标签 x 轴过度倾斜的检测。超时或参数异常时非零退出。

默认在准备位置 P0 记录。若使用实测后退距离 D，可追加 `-p offset_from_p0_m:=0.05` 等参数，单位为米。程序从深度均值中减去 D，结果必须大于 `tag_final_overshoot_m`（默认 0.01 m）。D 的测量误差会直接传入深度参考。偏航沿用 `atan2(R[2,0], R[0,0])`，取圆均值，标准差按圆均值附近的角差计算。

标准输出包含样本标准差和可供复核的 `tag_ref_x_m`、`tag_p0_z_m`、`tag_ref_yaw_rad`。结果只反映输入观测，不能据此确认接触、受力或实机安全。仅用合成消息验证过示教流程。

目标检测的可选加速配置见 源码根目录下 `docs/jetson.md` 的“原生 TensorRT 检测”一节。
