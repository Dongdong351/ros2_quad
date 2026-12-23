#include <csignal>
#include <iostream>

#include "quad_hardware/can_watchdog.hpp"

namespace { volatile std::sig_atomic_t g_stop = 0; }

int main(int argc, char** argv) {
  std::cout << std::unitbuf;  // 한 줄씩 바로 낸다. 전원이 끊겨도 로그에 남는다.
  std::signal(SIGINT, [](int) { g_stop = 1; });  // 끝낼 때 아무것도 보내지 않는다
  std::signal(SIGTERM, [](int) { g_stop = 1; });
  return quad_hardware::tools::can_watchdog({argv + 1, argv + argc}, std::cout, g_stop);
}
