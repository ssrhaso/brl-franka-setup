// Straight-line move of the hand that STAYS at the end, with an optional contact guard.
// For the BRL Panda. Called by ~/franka/pick_test.py (which asks for Enter first).
// Use: guarded_move <robot IP> <dx cm> <dy cm> <dz cm> <speed cm/s> <guard 0|1> [force N, 2-10, default 6]
//   guard 1: the move stops when the force on the hand changes by more than 6 N
//            (the fingertips touch the table). guard 0: no force check.
// Limits: x and y steps up to 10 cm, z up to 30 cm, speed up to 5 cm/s.
// The reported hand height may not go below 3 cm.
// Output last line: RESULT moved_cm=<..> contact=<0|1>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

int main(int argc, char** argv) {
  if (argc != 7 && argc != 8) {
    std::cerr << "Use: " << argv[0] << " <robot IP> <dx cm> <dy cm> <dz cm> <speed cm/s> <guard 0|1> [force N]"
              << std::endl;
    return -1;
  }
  const std::array<double, 3> d = {{std::atof(argv[2]) / 100.0, std::atof(argv[3]) / 100.0,
                                    std::atof(argv[4]) / 100.0}};
  const double v_max = std::atof(argv[5]) / 100.0;
  const bool guard = std::atoi(argv[6]) == 1;
  const double dist = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
  if (std::fabs(d[0]) > 0.10 || std::fabs(d[1]) > 0.10 || std::fabs(d[2]) > 0.30 || dist < 1e-4 ||
      v_max <= 0.0 || v_max > 0.05) {
    std::cerr << "Step or speed outside the limits. Not moving." << std::endl;
    return -1;
  }
  const std::array<double, 3> dir = {{d[0] / dist, d[1] / dist, d[2] / dist}};
  const double kAccel = 0.05;         // m/s^2, ramp up
  const double kDecel = 0.20;         // m/s^2, ramp down
  // N, change from the start value. Optional 7th argument, 2 to 10 N (default 6).
  const double kForceLimit = argc == 8 ? std::min(10.0, std::max(2.0, std::atof(argv[7]))) : 6.0;
  const double kMinHeight = 0.03;     // m, lowest reported hand height

  double t = 0.0, v = 0.0, travelled = 0.0, f_base = 0.0, f_filt = 0.0;
  int n_base = 0;
  bool stopping = false, contact = false, floor_stop = false;

  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    if (robot.readOnce().robot_mode == franka::RobotMode::kReflex) {
      robot.automaticErrorRecovery();
    }
    setDefaultBehavior(robot);
    // Higher reflex limits than the guard, so that the guard acts first.
    robot.setCollisionBehavior({{20, 20, 18, 18, 16, 14, 12}}, {{20, 20, 18, 18, 16, 14, 12}},
                               {{20, 20, 20, 25, 25, 25}}, {{20, 20, 20, 25, 25, 25}});

    robot.control([&](const franka::RobotState& s, franka::Duration period) -> franka::CartesianVelocities {
      const double dt = period.toSec();
      t += dt;
      const double fz = s.O_F_ext_hat_K[2];
      if (t < 0.2) {  // force baseline, while the hand is almost still
        f_base += fz;
        n_base++;
        f_filt = f_base / n_base;
      } else {
        f_filt = 0.9 * f_filt + 0.1 * fz;
        if (guard && !stopping && std::fabs(f_filt - f_base / n_base) > kForceLimit) {
          contact = true;
          stopping = true;
        }
      }
      if (!stopping && s.O_T_EE[14] < kMinHeight && dir[2] < 0.0) {
        floor_stop = true;
        stopping = true;
      }
      const double stop_dist = v * v / (2.0 * kDecel);
      if (!stopping && travelled + stop_dist >= dist) {
        stopping = true;
      }
      if (stopping) {
        v = std::max(0.0, v - kDecel * dt);
      } else {
        v = std::min(v_max, v + kAccel * dt);
      }
      travelled += v * dt;
      franka::CartesianVelocities out = {{dir[0] * v, dir[1] * v, dir[2] * v, 0.0, 0.0, 0.0}};
      if (stopping && v <= 0.0 && t > 0.0) {
        return franka::MotionFinished(out);
      }
      return out;
    });
  } catch (const franka::Exception& e) {
    std::cout << "Error: " << e.what() << std::endl;
    std::cout << "RESULT moved_cm=" << travelled * 100 << " contact=" << contact << " error=1" << std::endl;
    return -1;
  }
  if (floor_stop) {
    std::cout << "Stopped at the lowest allowed height." << std::endl;
  }
  std::cout << "RESULT moved_cm=" << travelled * 100 << " contact=" << contact << std::endl;
  return 0;
}
