// Communication test WITHOUT the start-pose move, for the BRL Panda.
// It holds the arm where it is now for 10 s (gravity compensation only, zero extra torque)
// and reports the control command success rate. With the correct load set (see
// setDefaultBehavior in examples_common.cpp), the arm should stay still.
// Safety: if any joint drifts more than 0.05 rad (about 3 degrees), the test ends at once.
#include <array>
#include <cmath>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " <robot-hostname>" << std::endl;
    return -1;
  }
  const double kMaxDrift = 0.05;      // rad
  const uint64_t kDurationMs = 10000;  // 10 s

  uint64_t time_ms = 0, counter = 0;
  double sum_rate = 0.0, min_rate = 1.0, max_drift = 0.0;
  bool drift_stop = false;

  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    franka::RobotState state = robot.readOnce();
    if (state.robot_mode == franka::RobotMode::kReflex) {
      std::cout << "Clearing the previous error (no motion)..." << std::endl;
      robot.automaticErrorRecovery();
    }
    setDefaultBehavior(robot);
    std::array<double, 7> q0 = robot.readOnce().q;

    std::cout << "The arm will NOT go anywhere. It will hold its current position for 10 s." << std::endl
              << "If it drifts more than 3 degrees, the test stops by itself." << std::endl
              << "Hand on the user stop. Press Enter to start..." << std::endl;
    std::cin.ignore();

    franka::Torques zero{{0, 0, 0, 0, 0, 0, 0}};
    robot.control(
        [&](const franka::RobotState& s, franka::Duration period) -> franka::Torques {
          time_ms += period.toMSec();
          if (time_ms == 0) {
            return zero;
          }
          counter++;
          sum_rate += s.control_command_success_rate;
          if (s.control_command_success_rate < min_rate) {
            min_rate = s.control_command_success_rate;
          }
          for (size_t i = 0; i < 7; i++) {
            double d = std::fabs(s.q[i] - q0[i]);
            if (d > max_drift) {
              max_drift = d;
            }
          }
          if (max_drift > kMaxDrift) {
            drift_stop = true;
            return franka::MotionFinished(zero);
          }
          if (counter % 1000 == 0) {
            std::cout << "t=" << time_ms / 1000 << " s  success rate "
                      << s.control_command_success_rate << "  max drift "
                      << max_drift * 180.0 / M_PI << " deg" << std::endl;
          }
          if (time_ms >= kDurationMs) {
            return franka::MotionFinished(zero);
          }
          return zero;
        },
        false, 1000);
  } catch (const franka::Exception& e) {
    std::cout << "Error: " << e.what() << std::endl;
  }

  std::cout << std::endl << "==== Result ====" << std::endl
            << "Time run: " << time_ms << " ms, samples: " << counter << std::endl
            << "Lost robot states: " << (time_ms > counter ? time_ms - counter : 0) << std::endl
            << "Success rate avg: " << (counter ? sum_rate / counter : 0) << "  min: " << min_rate
            << std::endl
            << "Max joint drift: " << max_drift * 180.0 / M_PI << " deg" << std::endl;
  if (drift_stop) {
    std::cout << "STOPPED: the arm drifted more than 3 degrees (load setting still not right)."
              << std::endl;
  }
  return 0;
}
