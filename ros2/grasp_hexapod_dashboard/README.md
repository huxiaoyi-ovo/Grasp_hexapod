# 本机模拟看板

先完成源码根目录下 `README.md` 中的“环境准备与构建”。默认只读，挂接已有演示进程时请使用相同的 ROS_DOMAIN_ID、namespace 和 local_shm 参数。独立启动或加载演示都只监听 127.0.0.1，默认端口 8080。

```bash
ros2 launch grasp_hexapod_dashboard dashboard.launch.py namespace:=hexapod_sim/demo
ros2 launch grasp_hexapod_dashboard dashboard.launch.py namespace:=hexapod_sim/demo start_demo:=true enable_controls:=true
```

以上命令二选一。浏览器打开 http://127.0.0.1:8080/ 。第二条启动双 mock 板、合成图像和导航输入、行为树与看板，等待手动任务。遥控链可在第二条命令追加 `remote_test:=true`。先轻触并松开平移摇杆的中心，发送一次中立 Joy，再用 LB 回正，随后拖动摇杆。中止或断流后也要先发中立帧。离开页面、松手或停止输入会归零。主链手动行走模式仅发送零速，10 秒后撤回速度流，控制器按断流处理。主链任务和手动模式互斥。

- 主控台汇总阶段、健康、相机和建议。LoRa 面板使用 ROS 话题发收，未启动串口。任务只在当前阶段放行。
- 相机断流或状态轮询失败时，主控台会清除旧画面。时间戳异常显示“时间戳过期或超前”。将鼠标悬停在故障原因上可查看含原始话题名的完整信息。
- “传感器在线”只统计在线且数据新鲜的通道。即使显示 5 / 5，模拟定位精度也可能超限。主控台独立显示最新 RTK 三轴方差（m²）。当新鲜模拟状态明确报告精度超限时，传感器区域会显示“模拟 RTK 精度超限”。若新鲜行为树快照处于 `WaitRtkPrecise`，同处会提示行为树正在等待定位精度。恢复、模拟状态过期或连接中断时清除超限提示。提示消失本身不能证明定位达标。
- 仿真注入通过 SimInject 调用模拟节点。对接必须先出现新鲜的对齐状态，再人工确认锁紧。
- 模式服务返回动作终态。网页显示“已受理”时仍需等待最终结果。中止用于本看板手动模式和行为树任务，不接管外部手动模式。
- 页面使用 `GET /api/state`、`GET /camera/front.jpg` 和 `GET /camera/dock.jpg`。同源 `POST /api/command` 只接受有限枚举值及受限 Joy 数据。Host 和 Origin 必须使用 127.0.0.1 加实际端口，localhost 别名与跨源请求会被拒绝。仅适用于受信任的本机模拟环境，不提供外部网络认证。
