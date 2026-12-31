#include <fstream>
#include <iomanip>
#include <limits>

#include "grasp_hexapod_control_cpp/types.h"

int main(int argc, char** argv) {
  namespace core = grasp_hexapod_control_cpp;
  if (argc != 2) return 2;
  std::ofstream out(argv[1]);
  out << std::setprecision(std::numeric_limits<double>::max_digits10) << "{\n";
  const auto pose = core::makeQStand();
  for (int leg = 0; leg < core::kLegCount; ++leg) {
    for (int joint = 0; joint < core::kJointCount; ++joint) {
      if (leg || joint) out << ",\n";
      out << "  \"" << core::kLegNames[leg] << "_" << core::kJointNames[joint]
          << "_joint\": " << pose[leg][joint];
    }
  }
  out << "\n}\n";
  out.close();
  return out ? 0 : 1;
}
