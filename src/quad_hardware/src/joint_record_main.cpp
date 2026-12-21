#include <unistd.h>

#include <iostream>

#include "quad_hardware/can_tools.hpp"

int main(int argc, char** argv) {
  std::cout << std::unitbuf;  // 한 줄씩 바로 낸다. 전원이 끊겨도 tee에 남는다.
  return quad_hardware::tools::joint_record({argv + 1, argv + argc}, std::cout, STDIN_FILENO);
}
