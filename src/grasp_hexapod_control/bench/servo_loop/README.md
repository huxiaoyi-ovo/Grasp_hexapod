# 舵机在环行走仿真

真实 C++ `GraspController`（链接 `devel/lib/libgrasp_hexapod_control_core.so`）+ 舵机节点两板读写时序 + 拟合舵机模型，离线评估行走推进比、守卫截断、抬腿。

```bash
./build.sh                      # 先在工作区根目录 ./build_release.sh
./sim_walk out.csv DLY KP VMAX AMAX D_MS TIMING GUARD [ENVELOPE RATE LAG FAULT_ERR FAULT_FRAMES]
python3 analyze.py out.csv
```

| 参数 | 含义 | 现有舵机（2026-12-08 由实机 motion_diag 拟合） |
|---|---|---|
| DLY | 纯延迟 s | 0.015 |
| KP | P 增益 1/s | 30 |
| VMAX | 限速 rad/s | 未辨识；主看 2.5–3.0，1.5 为最坏情况 |
| AMAX | 限加速度 rad/s² | 70 |
| D_MS | MOVE_TIME 插补时长 | 33（舵机节点默认） |
| TIMING | 0 = 现有两板定时器先写后读；1 = 假设的读写流水线 | 0 |
| GUARD | 行走跟踪守卫 | 1（实机默认开启） |

理想舵机：`./sim_walk ideal.csv 0 1000 100 100000 0 0 1`。

场景固定：前进 0.1/0.2、右移 0.1/0.2、右前 0.2、偏航 0.48/0.95、后退 0.2，每段 5 s，中间停 2 s；每段统计去掉起步 1.5 s 和末尾 0.2 s。

`analyze.py` 输出列：

- 推进%：舵机实际位置，几何接触（足端不高于最低 3 足均值 + 1 mm 的腿算支撑），主口径。
- 规划%：控制器目标 + 规划支撑状态，等于规划上限。
- 旧口径：12-08 之前的估计器（3 mm 高差阈值），把贴地低飞的摆动腿算成支撑，系统性偏低；只用于和旧结论对照。
- 规划下弓：规划摆动足端低于支撑面的最大深度（负数 = 擦地）。
