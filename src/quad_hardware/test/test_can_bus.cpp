#include <gtest/gtest.h>

#include <linux/can.h>
#include <linux/can/error.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <thread>

#include "quad_hardware/can_bus.hpp"

using quad_hardware::CanBus;
using quad_hardware::RxStatus;
using quad_hardware::robstride::Frame;

namespace {
using Bytes = std::array<uint8_t, 8>;
using Clock = std::chrono::steady_clock;

// 안전: 실제 모터 버스(can2~can6)를 열면 모터가 움직일 수 있다. vcan이 아니면 시험을 바로 끝낸다.
const char* only_vcan(const char* name) {
  if (std::string_view(name).substr(0, 4) != "vcan") {
    std::fprintf(stderr, "vcan이 아닌 인터페이스 %s: 시험 중단\n", name);
    std::abort();
  }
  return name;
}
const char* kBus = only_vcan("vcan0");

// 상대 역할. 차단 소켓이고 받기는 1초에서 끝난다.
class Peer {
 public:
  explicit Peer(const char* name) {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    timeval tv{1, 0};
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(if_nametoindex(only_vcan(name)));
    ok_ = fd_ >= 0 && addr.can_ifindex > 0 && ::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
  }
  ~Peer() { if (fd_ >= 0) ::close(fd_); }
  bool ok() const { return ok_; }
  // 성공이면 0, 실패면 errno
  int send(canid_t id, Bytes data = {}, uint8_t len = 8) {
    can_frame cf{};
    cf.can_id = id; cf.len = len;
    std::memcpy(cf.data, data.data(), 8);
    return ::write(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf)) ? 0 : errno;
  }
  bool receive(can_frame& cf) { return ::read(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf)); }

 private:
  int fd_{-1};
  bool ok_{false};
};

// vcan 배달은 softirq를 거치므로 상대가 보낸 직후에는 아직 없을 수 있다. 1초까지 기다린다.
RxStatus receive_wait(CanBus& bus, Frame& out) {
  const auto deadline = Clock::now() + std::chrono::seconds(1);
  RxStatus s;
  while ((s = bus.receive(out)) == RxStatus::Empty && Clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  return s;
}

class CanBusVcan : public ::testing::Test {
 protected:
  void SetUp() override {
    if (if_nametoindex(kBus) == 0)
      GTEST_SKIP() << "vcan0 없음. sudo modprobe vcan && sudo ip link add vcan0 type vcan && sudo ip link set vcan0 up";
    ASSERT_EQ(bus.open(kBus), 0);
    ASSERT_TRUE(peer.ok());
  }
  CanBus bus;
  Peer peer{kBus};
};
}  // namespace

// ① vcan 없이도 돈다
TEST(CanBusOpen, MissingInterfaceFails) {
  CanBus bus;
  EXPECT_EQ(bus.open(only_vcan("vcan_none_q7")), ENODEV);
  EXPECT_FALSE(bus.is_open());
  EXPECT_EQ(bus.stats().last_errno, ENODEV);
  EXPECT_EQ(bus.open(only_vcan("vcan0123456789abcdef")), ENAMETOOLONG);  // IFNAMSIZ 16
  EXPECT_EQ(bus.open(only_vcan("vcan")), ENODEV);
}

// ⑦ 열지 않은(닫힌) 소켓
TEST(CanBusOpen, ClosedFailsAndCounts) {
  CanBus bus;
  Frame f;
  EXPECT_FALSE(bus.send(f));
  EXPECT_EQ(bus.stats().tx_failed, 1u);
  EXPECT_EQ(bus.stats().last_errno, EBADF);
  EXPECT_EQ(bus.receive(f), RxStatus::SocketError);
  EXPECT_EQ(bus.stats().tx_frames, 0u);
}

// ② 29비트 id, EFF 플래그, 데이터 8바이트 그대로
TEST_F(CanBusVcan, SendArrivesAsExtendedFrame) {
  const Frame f{0x0300FD01, 8, {1, 2, 3, 4, 5, 6, 7, 0xFF}};
  ASSERT_TRUE(bus.send(f));
  can_frame cf{};
  ASSERT_TRUE(peer.receive(cf));
  EXPECT_EQ(cf.can_id, 0x0300FD01u | CAN_EFF_FLAG);
  EXPECT_EQ(cf.len, 8);
  EXPECT_EQ(std::memcmp(cf.data, f.data.data(), 8), 0);
  EXPECT_EQ(bus.stats().tx_frames, 1u);
  EXPECT_EQ(bus.stats().tx_failed, 0u);
}

TEST_F(CanBusVcan, SendRejectsIdOver29Bits) {
  EXPECT_FALSE(bus.send(Frame{0x20000001, 8, {}}));  // bit 29 = CAN_ERR_FLAG 자리
  EXPECT_EQ(bus.stats().tx_failed, 1u);
  EXPECT_EQ(bus.stats().last_errno, EINVAL);
}

// ③ 받기, 빈 버스에서는 막히지 않음(HW-04)
TEST_F(CanBusVcan, ReceiveExtendedAndEmptyDoesNotBlock) {
  Frame f;
  const auto t0 = Clock::now();
  EXPECT_EQ(bus.receive(f), RxStatus::Empty);
  EXPECT_LT(Clock::now() - t0, std::chrono::milliseconds(10));

  ASSERT_EQ(peer.send(0x0200FD0C | CAN_EFF_FLAG, {9, 8, 7, 6, 5, 4, 3, 2}), 0);
  ASSERT_EQ(receive_wait(bus, f), RxStatus::Frame);
  EXPECT_EQ(f.id, 0x0200FD0Cu);
  EXPECT_EQ(f.len, 8);
  EXPECT_EQ(f.data, (Bytes{9, 8, 7, 6, 5, 4, 3, 2}));
  EXPECT_EQ(bus.receive(f), RxStatus::Empty);
  EXPECT_EQ(bus.stats().rx_frames, 1u);
}

// DLC는 거르지 않고 넘긴다. 검사는 robstride::decode_*가 한다.
TEST_F(CanBusVcan, ShortFramePassesLength) {
  ASSERT_EQ(peer.send(0x0200FD01 | CAN_EFF_FLAG, {}, 3), 0);
  Frame f;
  ASSERT_EQ(receive_wait(bus, f), RxStatus::Frame);
  EXPECT_EQ(f.len, 3);
}

// ④ 표준 ID와 RTR은 넘기지 않고 센다
TEST_F(CanBusVcan, StandardAndRtrAreInvalid) {
  ASSERT_EQ(peer.send(0x123), 0);
  ASSERT_EQ(peer.send(0x0200FD01 | CAN_EFF_FLAG | CAN_RTR_FLAG, {}, 0), 0);
  ASSERT_EQ(peer.send(0x0200FD02 | CAN_EFF_FLAG), 0);
  Frame f{0xABC, 8, {}};
  EXPECT_EQ(receive_wait(bus, f), RxStatus::Invalid);
  EXPECT_EQ(receive_wait(bus, f), RxStatus::Invalid);
  EXPECT_EQ(f.id, 0xABCu);  // 버린 프레임은 out을 건드리지 않는다
  EXPECT_EQ(receive_wait(bus, f), RxStatus::Frame);
  EXPECT_EQ(f.id, 0x0200FD02u);
  EXPECT_EQ(bus.stats().rx_invalid, 2u);
  EXPECT_EQ(bus.stats().rx_frames, 1u);
}

// ⑤ 순서대로 모두
TEST_F(CanBusVcan, DrainsAllInOrder) {
  for (uint8_t i = 0; i < 20; ++i) ASSERT_EQ(peer.send((0x0200FD00 + i) | CAN_EFF_FLAG, {i}), 0);
  Frame f;
  for (uint8_t i = 0; i < 20; ++i) {
    ASSERT_EQ(receive_wait(bus, f), RxStatus::Frame);
    EXPECT_EQ(f.id, 0x0200FD00u + i);
    EXPECT_EQ(f.data[0], i);
  }
  EXPECT_EQ(bus.receive(f), RxStatus::Empty);
}

// ⑥ 내가 보낸 것은 돌아오지 않고, 같은 인터페이스의 다른 소켓이 보낸 것은 들어온다(HW-20)
TEST_F(CanBusVcan, OwnFramesDoNotEchoOtherSocketsDo) {
  CanBus other;
  ASSERT_EQ(other.open(kBus), 0);
  ASSERT_TRUE(bus.send(Frame{0x0100FD01, 8, {}}));
  can_frame cf{};
  ASSERT_TRUE(peer.receive(cf));  // 배달이 끝났다
  Frame f;
  ASSERT_EQ(receive_wait(other, f), RxStatus::Frame);
  EXPECT_EQ(f.id, 0x0100FD01u);
  EXPECT_EQ(bus.receive(f), RxStatus::Empty);
  EXPECT_EQ(bus.stats().rx_frames, 0u);
}

// ⑦ 닫은 뒤
TEST_F(CanBusVcan, CloseThenFails) {
  bus.close();
  EXPECT_FALSE(bus.is_open());
  Frame f;
  EXPECT_FALSE(bus.send(f));
  EXPECT_EQ(bus.stats().tx_failed, 1u);
  EXPECT_EQ(bus.stats().last_errno, EBADF);
  EXPECT_EQ(bus.receive(f), RxStatus::SocketError);
}

// ⑧ 다시 열기. 실패하면 닫힌 채로 남는다.
TEST_F(CanBusVcan, Reopen) {
  ASSERT_EQ(bus.open(kBus), 0);
  ASSERT_EQ(peer.send(0x0200FD03 | CAN_EFF_FLAG), 0);
  Frame f;
  ASSERT_EQ(receive_wait(bus, f), RxStatus::Frame);
  EXPECT_EQ(f.id, 0x0200FD03u);

  EXPECT_EQ(bus.open(only_vcan("vcan_none_q7")), ENODEV);
  EXPECT_FALSE(bus.is_open());
  EXPECT_FALSE(bus.send(f));
  EXPECT_EQ(bus.stats().last_errno, EBADF);

  ASSERT_EQ(bus.open(kBus), 0);
  EXPECT_TRUE(bus.send(f));
}

TEST_F(CanBusVcan, MoveTransfersSocket) {
  CanBus moved = std::move(bus);
  EXPECT_FALSE(bus.is_open());
  ASSERT_TRUE(moved.is_open());
  EXPECT_TRUE(moved.send(Frame{0x0100FD01, 8, {}}));
}

// ⑨ 상대가 오류 플래그를 세운 프레임을 보내 버스 오류를 흉내 낸다.
TEST_F(CanBusVcan, ErrorFrameReported) {
  const int err = peer.send(CAN_ERR_FLAG | CAN_ERR_BUSOFF, {0, CAN_ERR_CRTL_TX_PASSIVE});
  if (err != 0) GTEST_SKIP() << "커널이 오류 프레임 송신을 막음(errno " << err << "). vcan으로 재현 못 함";
  Frame f;
  ASSERT_EQ(receive_wait(bus, f), RxStatus::ErrorFrame);
  EXPECT_EQ(f.id, static_cast<uint32_t>(CAN_ERR_BUSOFF));
  EXPECT_EQ(f.data[1], CAN_ERR_CRTL_TX_PASSIVE);
  EXPECT_EQ(bus.stats().rx_error_frames, 1u);
  EXPECT_EQ(bus.stats().rx_frames, 0u);
}
