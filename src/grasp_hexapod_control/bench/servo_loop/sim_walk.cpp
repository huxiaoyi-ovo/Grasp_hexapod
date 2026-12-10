// 舵机在环离线仿真：真实 GraspController + 舵机节点时序 + 拟合的舵机模型。
// 用法与参数见同目录 README.md；构建：./build.sh。
// 舵机模型（2026-12-08 由首次实机 motion_diag 包拟合，闭环复现推进比 RMS 3.8 点）：
//   写入后按 MOVE_TIME 插补时长 D 线性斜坡 → 纯延迟 dly → P 控制 kp，限速 vmax，限加速度 amax。
#include "grasp_hexapod_control_cpp/control.h"
#include "grasp_hexapod_control_cpp/types.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <string>
#include <vector>
#include <algorithm>
namespace g = grasp_hexapod_control_cpp;
static const char* LEGS[6] = {"lb", "lf", "lm", "rb", "rf", "rm"};
// 板内读写顺序（servo_side_node: 左 lf,lm,lb；右 rf,rm,rb）→ 控制器腿序索引
static const int BOARD_LEGS[2][3] = {{1, 2, 0}, {4, 5, 3}};
struct Seg { double right, fwd, yaw, dur; const char* name; };
int main(int argc, char** argv) {
  // 参数：输出文件 dly kp vmax amax D_ms timing(0=现定时器,1=流水线) [scenario]
  if (argc < 8) { fprintf(stderr, "usage\n"); return 1; }
  const std::string out = argv[1];
  const double dly = atof(argv[2]), kp = atof(argv[3]), vmax = atof(argv[4]), amax = atof(argv[5]);
  const double Dur = atof(argv[6]) * 1e-3; const int timing = atoi(argv[7]);
  const double H = 1e-3, dt = 1.0 / 30.0;
  const std::string cfg = SERVO_LOOP_CONFIG_DIR;
  g::GraspController ctl(dt, false, false, g::ControlPaths{cfg + "/climb_compact.json", cfg + "/workspace_bounds.csv"});
  g::JointAngles q0 = g::makeQStand();
  ctl.resetToStand(q0);
  if (argc > 8) {
    ctl.walk_guard.enabled = atoi(argv[8]) != 0;
    if (argc > 9) ctl.walk_guard.envelope = atof(argv[9]);
    if (argc > 10) ctl.walk_guard.rate_limit = atof(argv[10]);
    if (argc > 11) ctl.walk_guard.lag_frames = atoi(argv[11]);
    if (argc > 12) ctl.walk_guard.fault_error = atof(argv[12]);
    if (argc > 13) ctl.walk_guard.fault_frames = atoi(argv[13]);
  }
  std::vector<Seg> plan = {{0, 0, 0, 3.0, "静止"},
      {0, 0.10, 0, 5, "前进 0.10"}, {0, 0, 0, 2, "停"}, {0, 0.20, 0, 5, "前进 0.20"}, {0, 0, 0, 2, "停"},
      {0.10, 0, 0, 5, "右移 0.10"}, {0, 0, 0, 2, "停"}, {0.20, 0, 0, 5, "右移 0.20"}, {0, 0, 0, 2, "停"},
      {0.1414, 0.1414, 0, 5, "右前 0.20"}, {0, 0, 0, 2, "停"},
      {0, 0, 0.48, 5, "偏航+ 0.48"}, {0, 0, 0, 2, "停"}, {0, 0, 0.95, 5, "偏航+ 0.95"}, {0, 0, 0, 2, "停"},
      {0, -0.20, 0, 5, "后退 0.20"}, {0, 0, 0, 2, "停"},
      {0, 0.10, 0.30, 5, "前进+偏航"}, {0, 0, 0, 2, "停"}};
  double T = 0; for (auto& s : plan) T += s.dur;
  const int N = int(T / H) + 1;
  // 舵机状态
  double p[18], v[18], s0[18], s1[18]; long ts[18];
  for (int q = 0; q < 18; ++q) { p[q] = q0[q / 3][q % 3]; v[q] = 0; s0[q] = s1[q] = p[q]; ts[q] = -1000000; }
  const int nd = std::max(0, int(std::lround(dly / H)));
  std::vector<std::array<double, 18>> sbuf(nd + 1);
  for (auto& b : sbuf) for (int q = 0; q < 18; ++q) b[q] = p[q];
  // 控制器发布的最新目标；反馈
  double des[18]; for (int q = 0; q < 18; ++q) des[q] = p[q];
  g::JointAngles fb = q0; double fb_stamp[6] = {0}, used_stamp[6] = {-1, -1, -1, -1, -1, -1};
  // 板定时：现状两板周期略不同 → 相位漂移；流水线：两板对齐 33.333 ms 网格
  const double per[2] = {timing ? dt : 1.0 / 30.0, timing ? dt : 1.0 / 30.02};
  double next_start[2] = {0.0, timing ? 0.0 : 0.011};
  struct Ev { long k; int q; double val; bool is_write; };
  std::deque<Ev> evs;  // 未来事件：写入或读取
  std::vector<std::pair<long, int>> leg_pub; // (时刻, 腿) 反馈发布
  double read_val[18];
  FILE* f = fopen(out.c_str(), "w");
  fprintf(f, "t,seg,right,fwd,yaw,clip,env,terr,gs,tr,st0,st1,st2,st3,st4,st5");
  for (int q = 0; q < 18; ++q) fprintf(f, ",d%d", q);
  for (int q = 0; q < 18; ++q) fprintf(f, ",c%d", q);
  for (int q = 0; q < 18; ++q) fprintf(f, ",p%d", q);
  fprintf(f, "\n");
  long pending_ctl = -1; double t_seg0 = 0; int si = 0;
  const double WR = 0.96e-3, RD = 2.1e-3, WT = 8.6e-3, CTL_LAT = 1.5e-3;
  std::vector<double> wait_log;
  for (long k = 0; k < N; ++k) {
    const double t = k * H;
    while (si + 1 < (int)plan.size() && t >= t_seg0 + plan[si].dur) { t_seg0 += plan[si].dur; ++si; }
    // 板循环开始
    for (int b = 0; b < 2; ++b) {
      if (t + 1e-9 >= next_start[b]) {
        const double st = next_start[b]; next_start[b] += per[b];
        if (timing == 0) {   // 现状：写 9 → 读 9
          for (int li = 0; li < 3; ++li) for (int j = 0; j < 3; ++j) {
            const int L = BOARD_LEGS[b][li], q = L * 3 + j, n = li * 3 + j;
            evs.push_back({long(std::lround((st + (n + 1) * WR) / H)), q, des[q], true});
            evs.push_back({long(std::lround((st + WT + (n + 1) * RD) / H)), q, 0, false});
          }
        } else {             // 流水线：读 9 → (控制器算) → 写 9；写在读完 + 控制延迟 + 等待后
          for (int li = 0; li < 3; ++li) for (int j = 0; j < 3; ++j) {
            const int L = BOARD_LEGS[b][li], q = L * 3 + j, n = li * 3 + j;
            evs.push_back({long(std::lround((st + (n + 1) * RD) / H)), q, 0, false});
            // 写入值在写入时刻取最新 des（写事件 val 留空，执行时读 des）
            evs.push_back({long(std::lround((st + 9 * RD + 3.5e-3 + (n + 1) * WR) / H)), q, NAN, true});
          }
        }
      }
    }
    // 处理到期事件
    for (auto it = evs.begin(); it != evs.end();) {
      if (it->k == k) {
        const int q = it->q;
        if (it->is_write) {
          const double val = std::isnan(it->val) ? des[q] : it->val;
          s0[q] = p[q]; s1[q] = val; ts[q] = k;
        } else {
          read_val[q] = p[q];
          if (q % 3 == 2) {  // 该腿第 3 个关节读完 → 发布
            const int L = q / 3;
            for (int j = 0; j < 3; ++j) fb[L][j] = read_val[L * 3 + j];
            fb_stamp[L] = t;
          }
        }
        it = evs.erase(it);
      } else ++it;
    }
    // 控制器：6 腿都有新反馈 → CTL_LAT 后发布
    bool all_new = true; for (int L = 0; L < 6; ++L) all_new = all_new && fb_stamp[L] > used_stamp[L];
    if (all_new && pending_ctl < 0) {
      for (int L = 0; L < 6; ++L) used_stamp[L] = fb_stamp[L];
      pending_ctl = k + long(std::lround(CTL_LAT / H));
      const Seg& sg = plan[si];
      const Eigen::Vector4d cmd(sg.right, sg.fwd, 0.0, sg.yaw);
      // 规划支撑状态在 update 之前取：update 内部会在相位边界翻转 gaits_/transfer_active_，
      // 翻转后的状态属于下一帧；本行 D 是用调用前状态规划出的目标。
      const auto& am = ctl.approach_mode;
      int st_row[6];
      const int gs_row = int(am.gait_started), tr_row = int(am.transfer_active_);
      for (int L = 0; L < 6; ++L) st_row[L] = int(!am.gait_started || am.transfer_active_ || am.stanceMask()[L]);
      g::JointAngles qd = ctl.update(fb, cmd);
      for (int q = 0; q < 18; ++q) des[q] = qd[q / 3][q % 3];  // 发布延迟内不影响（舵机节点按快照取）
      fprintf(f, "%.4f,%d,%.4f,%.4f,%.4f,%d,%d,%.4f", t, si, sg.right, sg.fwd, sg.yaw, ctl.last_update_velocity_limit_clip_count, ctl.last_update_envelope_clip_count, ctl.last_walk_tracking_error);
      // 规划支撑状态：未起步或交接中全部视为支撑（见 ApproachMode::stanceMask 注释）。
      fprintf(f, ",%d,%d", gs_row, tr_row);
      for (int L = 0; L < 6; ++L) fprintf(f, ",%d", st_row[L]);
      for (int q = 0; q < 18; ++q) fprintf(f, ",%.5f", des[q]);
      for (int q = 0; q < 18; ++q) fprintf(f, ",%.5f", fb[q / 3][q % 3]);
      for (int q = 0; q < 18; ++q) fprintf(f, ",%.5f", p[q]);
      fprintf(f, "\n");
    }
    if (pending_ctl >= 0 && k >= pending_ctl) pending_ctl = -1;
    // 舵机动力学
    std::array<double, 18> sp{};
    for (int q = 0; q < 18; ++q) {
      const double fr = Dur > 0 ? std::min(1.0, std::max(0.0, (k - ts[q]) * H / Dur)) : 1.0;
      sp[q] = s0[q] + (s1[q] - s0[q]) * fr;
    }
    sbuf[k % (nd + 1)] = sp;
    const auto& r = sbuf[(k + 1) % (nd + 1)];
    for (int q = 0; q < 18; ++q) {
      const double vd = std::max(-vmax, std::min(vmax, kp * (r[q] - p[q])));
      v[q] += std::max(-amax * H, std::min(amax * H, vd - v[q]));
      p[q] += v[q] * H;
    }
  }
  fclose(f);
  fprintf(stderr, "fault=%d err=%.3f\n", (int)ctl.walk_guard_fault, ctl.last_walk_tracking_error);
  return 0;
}
