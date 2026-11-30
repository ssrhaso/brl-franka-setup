// Very small first-motion test for the BRL Panda.
// It turns ONLY joint 7 (the last wrist joint: the hand rotates in place) by +5 degrees,
// slowly, then back to where it started. All other joints are held at their current angles.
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
  const double kDelta = 5.0 * M_PI / 180.0;  // 5 degrees
  const double kSpeed = 0.1;                 // 10% of the example default speed
  const double kQ7Min = -2.8973, kQ7Max = 2.8973;

  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);

    franka::RobotState state = robot.readOnce();
    std::cout << "Robot mode before start: "
              << (state.robot_mode == franka::RobotMode::kReflex ? "Reflex (error)" : "OK")
              << ". Last errors: " << state.last_motion_errors << std::endl;
    if (state.robot_mode == franka::RobotMode::kReflex) {
      std::cout << "Clearing the error (this does not move the arm)..." << std::endl;
      robot.automaticErrorRecovery();
    }
    setDefaultBehavior(robot);

    state = robot.readOnce();
    std::array<double, 7> q_start = state.q;
    std::array<double, 7> q_goal = q_start;
    q_goal[6] += kDelta;
    if (q_goal[6] > kQ7Max - 0.1) {
      q_goal[6] = q_start[6] - kDelta;  // turn the other way if near the limit
    }
    if (q_goal[6] < kQ7Min + 0.1) {
      std::cerr << "Joint 7 is too close to its limit. Not moving." << std::endl;
      return -1;
    }

    std::cout << "Joint 7 now: " << q_start[6] * 180.0 / M_PI << " deg. Goal: "
              << q_goal[6] * 180.0 / M_PI << " deg. All other joints stay still." << std::endl
              << "The hand will rotate 5 degrees slowly, then rotate back." << std::endl
              << "Hand on the user stop. Press Enter to move..." << std::endl;
    std::cin.ignore();

    MotionGenerator there(kSpeed, q_goal);
    robot.control(there);
    std::cout << "Reached +5 degrees. Moving back..." << std::endl;

    MotionGenerator back(kSpeed, q_start);
    robot.control(back);
    std::cout << "Done. Back at the start position." << std::endl;
  } catch (const franka::Exception& e) {
    std::cout << "Error: " << e.what() << std::endl;
    return -1;
  }
  return 0;
}
