#include "quad_hardware/can_bus.hpp"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace quad_hardware {

CanBus::~CanBus() { close(); }

CanBus::CanBus(CanBus&& other) noexcept
    : fd_(std::exchange(other.fd_, -1)), stats_(other.stats_) {}

CanBus& CanBus::operator=(CanBus&& other) noexcept {
  if (this != &other) {
    close();
    fd_ = std::exchange(other.fd_, -1);
    stats_ = other.stats_;
  }
  return *this;
}

void CanBus::close() noexcept {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

int CanBus::open(const char* interface_name) noexcept {
  close();
  const auto fail = [this](int err) { stats_.last_errno = err; return err; };
  if (std::strlen(interface_name) >= IFNAMSIZ) return fail(ENAMETOOLONG);
  // ifindex 0은 "모든 CAN 인터페이스"로 묶이므로 이름을 못 찾으면 여기서 끝낸다.
  const unsigned index = if_nametoindex(interface_name);
  if (index == 0) return fail(errno);

  const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0) return fail(errno);
  // 버스 오류도 프레임으로 받는다. read()가 세고, bus-off면 그 버스의 fault를 올린다(DESIGN 14.2).
  const can_err_mask_t err_mask = CAN_ERR_MASK;
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = static_cast<int>(index);
  if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask, sizeof(err_mask)) < 0 ||
      ::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    const int err = errno;
    ::close(fd);
    return fail(err);
  }
  fd_ = fd;
  return 0;
}

RxStatus CanBus::receive(robstride::Frame& out) noexcept {
  can_frame cf;
  const ssize_t n = ::read(fd_, &cf, sizeof(cf));
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return RxStatus::Empty;
    stats_.last_errno = errno;
    return RxStatus::SocketError;
  }
  const bool error_frame = cf.can_id & CAN_ERR_FLAG;
  if (n != static_cast<ssize_t>(sizeof(cf)) ||
      (!error_frame && (!(cf.can_id & CAN_EFF_FLAG) || (cf.can_id & CAN_RTR_FLAG)))) {
    ++stats_.rx_invalid;
    return RxStatus::Invalid;
  }
  ++(error_frame ? stats_.rx_error_frames : stats_.rx_frames);
  out.id = cf.can_id & (error_frame ? CAN_ERR_MASK : CAN_EFF_MASK);
  out.len = cf.len;  // DLC 검사는 robstride::decode_*가 한다
  std::memcpy(out.data.data(), cf.data, out.data.size());
  return error_frame ? RxStatus::ErrorFrame : RxStatus::Frame;
}

bool CanBus::send(const robstride::Frame& frame) noexcept {
  // 29비트를 넘는 id는 RTR·오류 플래그 자리를 건드린다. 잘라 보내면 다른 모터로 간다. len > 8은 커널이 EINVAL로 막는다.
  if (frame.id > robstride::kMaxExtendedId) {
    ++stats_.tx_failed;
    stats_.last_errno = EINVAL;
    return false;
  }
  can_frame cf{};
  cf.can_id = frame.id | CAN_EFF_FLAG;
  cf.len = frame.len;
  std::memcpy(cf.data, frame.data.data(), sizeof(cf.data));
  const ssize_t n = ::write(fd_, &cf, sizeof(cf));
  if (n != static_cast<ssize_t>(sizeof(cf))) {
    ++stats_.tx_failed;
    stats_.last_errno = n < 0 ? errno : EIO;
    return false;
  }
  ++stats_.tx_frames;
  return true;
}

}  // namespace quad_hardware
