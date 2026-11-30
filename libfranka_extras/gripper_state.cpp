// Read-only: prints the state of the Franka Hand. Moves nothing.
#include <iostream>
#include <franka/exception.h>
#include <franka/gripper.h>
int main(int argc, char** argv) {
  if (argc != 2) { std::cerr << "Use: " << argv[0] << " <robot IP>" << std::endl; return -1; }
  try {
    franka::Gripper gripper(argv[1]);
    franka::GripperState s = gripper.readOnce();
    std::cout << "width " << s.width * 1000 << " mm, max width " << s.max_width * 1000
              << " mm, grasped " << s.is_grasped << ", temperature " << s.temperature << " C" << std::endl;
  } catch (const franka::Exception& e) { std::cout << "Error: " << e.what() << std::endl; return -1; }
  return 0;
}
