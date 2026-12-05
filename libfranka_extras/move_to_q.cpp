// Move the arm to 7 given joint angles, with the smooth joint motion of the libfranka examples (MotionGenerator).
// For the BRL Panda: puts the hand back at the home pose of the experiment (the home Q line in LOG.md), with the
// same position AND orientation as in the goal images.
// Use: move_to_q <robot IP> <q1> <q2> <q3> <q4> <q5> <q6> <q7> [speed factor 0.05-0.3, default 0.1]
// It refuses to move if a joint is more than 1.2 rad from its target (check the wrist camera cable first).
// Output last line: RESULT done, or an error.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

int main(int argc, char** argv) {
  if (argc != 9 && argc != 10) {
    std::cerr << "Use: " << argv[0] << " <robot IP> <q1> ... <q7> [speed factor 0.05-0.3]" << std::endl;
    return -1;
  }
  std::array<double, 7> q_goal;
  for (size_t i = 0; i < 7; i++) {
    q_goal[i] = std::atof(argv[2 + i]);
  }
  const double speed = argc == 10 ? std::atof(argv[9]) : 0.1;
  if (speed < 0.05 || speed > 0.3) {
    std::cerr << "Speed factor outside 0.05-0.3. Not moving." << std::endl;
    return -1;
  }
  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    if (robot.readOnce().robot_mode == franka::RobotMode::kReflex) {
      robot.automaticErrorRecovery();
    }
    setDefaultBehavior(robot);
    const franka::RobotState s = robot.readOnce();
    double max_change = 0.0;
    for (size_t i = 0; i < 7; i++) {
      max_change = std::max(max_change, std::fabs(s.q[i] - q_goal[i]));
    }
    std::cout << "Largest joint change: " << max_change << " rad" << std::endl;
    if (max_change > 1.2) {
      std::cerr << "A joint must turn more than 1.2 rad. Not moving. Guide the arm nearer by hand first."
                << std::endl;
      return -1;
    }
    MotionGenerator motion_generator(speed, q_goal);
    robot.control(motion_generator);
  } catch (const franka::Exception& e) {
    std::cout << "Error: " << e.what() << std::endl;
    return -1;
  }
  std::cout << "RESULT done" << std::endl;
  return 0;
}
