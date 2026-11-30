// Small straight-line move of the hand, for the BRL Panda.
// Use: small_step_test <robot IP> <dx cm> <dy cm> <dz cm>
// The hand moves by (dx, dy, dz) in the robot base frame, slowly (4 s), waits 1 s, then
// moves back to the start. The orientation of the hand does not change.
// x: forward, away from the base. y: to the robot's left. z: up.
// Each value is limited to +/- 5 cm. This is the type of move that the V-JEPA 2-AC planner gives.
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

namespace {
const double kMaxStep = 0.05;   // m
const double kMoveTime = 4.0;   // s, one direction
const double kMinHeight = 0.10; // m, lowest allowed hand height above the base plane

franka::CartesianPose moveBy(franka::Robot& robot, const std::array<double, 3>& d) {
  std::array<double, 16> start{};
  double t = 0.0;
  franka::CartesianPose last(start);
  robot.control([&](const franka::RobotState& s, franka::Duration period) -> franka::CartesianPose {
    t += period.toSec();
    if (t == 0.0) {
      start = s.O_T_EE_c;
    }
    double u = std::min(t / kMoveTime, 1.0);
    double k = 0.5 * (1.0 - std::cos(M_PI * u));  // smooth start and stop
    std::array<double, 16> pose = start;
    pose[12] += d[0] * k;
    pose[13] += d[1] * k;
    pose[14] += d[2] * k;
    if (u >= 1.0) {
      return franka::MotionFinished(pose);
    }
    return pose;
  });
  return last;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 5) {
    std::cerr << "Use: " << argv[0] << " <robot IP> <dx cm> <dy cm> <dz cm>" << std::endl;
    return -1;
  }
  std::array<double, 3> d = {{std::atof(argv[2]) / 100.0, std::atof(argv[3]) / 100.0,
                              std::atof(argv[4]) / 100.0}};
  for (double v : d) {
    if (std::fabs(v) > kMaxStep) {
      std::cerr << "Each step must be between -5 and 5 cm. Not moving." << std::endl;
      return -1;
    }
  }

  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    franka::RobotState state = robot.readOnce();
    if (state.robot_mode == franka::RobotMode::kReflex) {
      std::cout << "Clearing the previous error (no motion)..." << std::endl;
      robot.automaticErrorRecovery();
    }
    setDefaultBehavior(robot);
    state = robot.readOnce();
    double x = state.O_T_EE[12], y = state.O_T_EE[13], z = state.O_T_EE[14];
    if (z + d[2] < kMinHeight) {
      std::cerr << "The hand would go below " << kMinHeight * 100 << " cm. Not moving." << std::endl;
      return -1;
    }
    std::cout << "Hand now at x=" << x * 100 << " y=" << y * 100 << " z=" << z * 100 << " cm." << std::endl
              << "It will move by dx=" << d[0] * 100 << " dy=" << d[1] * 100 << " dz=" << d[2] * 100
              << " cm in 4 s, wait 1 s, then move back." << std::endl
              << "Hand on the user stop. Press Enter to move..." << std::endl;
    std::cin.ignore();

    moveBy(robot, d);
    franka::RobotState mid = robot.readOnce();
    std::cout << "Reached: moved dx=" << (mid.O_T_EE[12] - x) * 100 << " dy=" << (mid.O_T_EE[13] - y) * 100
              << " dz=" << (mid.O_T_EE[14] - z) * 100 << " cm. Moving back..." << std::endl;
    robot.control([t = 0.0](const franka::RobotState& s, franka::Duration p) mutable -> franka::CartesianPose {
      t += p.toSec();  // hold for 1 s
      franka::CartesianPose pose(s.O_T_EE_c);
      return t >= 1.0 ? franka::MotionFinished(pose) : pose;
    });
    moveBy(robot, {{-d[0], -d[1], -d[2]}});
    franka::RobotState end = robot.readOnce();
    std::cout << "Done. Distance from the start: "
              << std::sqrt(std::pow(end.O_T_EE[12] - x, 2) + std::pow(end.O_T_EE[13] - y, 2) +
                           std::pow(end.O_T_EE[14] - z, 2)) * 1000
              << " mm. Success rate: " << end.control_command_success_rate << std::endl;
  } catch (const franka::Exception& e) {
    std::cout << "Error: " << e.what() << std::endl;
    return -1;
  }
  return 0;
}
