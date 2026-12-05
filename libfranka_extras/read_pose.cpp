// Read the robot state once and print the hand pose. NO MOTION.
// For the BRL Panda. Called by the scripts in ../robot/ before and after each move.
// Use: read_pose <robot IP>
// Output (one line each):
//   POSE <16 values of O_T_EE, column-major, as libfranka gives them>
//   Q <7 joint angles in rad>
//   MODE <robot mode number>
#include <iomanip>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Use: " << argv[0] << " <robot IP>" << std::endl;
    return -1;
  }
  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    const franka::RobotState s = robot.readOnce();
    std::cout << std::setprecision(9) << "POSE";
    for (double v : s.O_T_EE) {
      std::cout << " " << v;
    }
    std::cout << std::endl << "Q";
    for (double v : s.q) {
      std::cout << " " << v;
    }
    std::cout << std::endl << "MODE " << static_cast<int>(s.robot_mode) << std::endl;
  } catch (const franka::Exception& e) {
    std::cerr << "Error: " << e.what() << std::endl;
    return -1;
  }
  return 0;
}
