#!/usr/bin/env python3
"""Battery voltage from the power board (can6) -> /battery_state. Receive-only: this program never transmits.

The board answers only when queried, and this node does not query. It publishes one message per status reply, so
/battery_state exists only while the root tool runs: sudo ~/powerboard_logs/pbread --query --cycles 10000 (1 Hz).
Frame format and checks are the same as decode() of that tool (~/powerboard_logs/poller-build/src/lib.rs).

  battery_state_node.py --self-test   # decoding only: no CAN, no ROS
"""
import errno
import signal
import socket
import struct
import sys

BOARD_ID = 0xAA
STATUS_REPLY = 3


def decode(can_id, data):
    """Battery volts of a status reply, or None for any other frame. can_id carries the Linux EFF/RTR/ERR flags."""
    if can_id & 0xE0000000 != socket.CAN_EFF_FLAG or len(data) != 8:
        return None
    # Bits 8..23 of a status ID are changing data: only the low byte is the address.
    if (can_id >> 24) & 0x1F != STATUS_REPLY or can_id & 0xFF != BOARD_ID:
        return None
    return int.from_bytes(data[:2], "big") / 100.0


def self_test():
    # Reply captured on 2026-12-23: 50.99 V battery and motor, board 38 degC, flags 0xD00000, ID bits 8..23 = 65.
    can_id = 0x80000000 | 3 << 24 | 65 << 8 | 0xAA
    data = bytes.fromhex("13eb13eb26d00000")
    assert decode(can_id, data) == 50.99
    assert decode(can_id ^ 1 << 24, data) is None      # kind 2 (the query)
    assert decode(can_id ^ 1, data) is None            # another address
    assert decode(can_id | 0x40000000, data) is None   # RTR
    assert decode(can_id | 0x20000000, data) is None   # error frame
    assert decode(can_id & 0x7FFFFFFF, data) is None   # standard frame
    assert decode(can_id, data[:7]) is None            # wrong length
    print("self-test ok")


def run_node():
    import rclpy
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import Header

    # rclpy's own SIGINT/SIGTERM handler ends the loop below. Python's would also raise KeyboardInterrupt, even at exit.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    rclpy.init()
    node = rclpy.create_node("battery_state")
    log = node.get_logger()
    interface = node.declare_parameter("interface", "can6").value
    pub = node.create_publisher(BatteryState, "/battery_state", 10)
    nan = float("nan")
    try:
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
            sock.bind((interface,))
            sock.settimeout(0.5)  # so that rclpy.ok() is checked
            log.info(f"{interface} 수신 전용. 전원보드 응답이 있을 때만 /battery_state를 낸다")
            while rclpy.ok():
                try:
                    frame, _, flags, _ = sock.recvmsg(16)
                except TimeoutError:
                    continue
                except OSError as e:
                    if e.errno != errno.ENETDOWN:
                        raise
                    # The query tool takes the interface down after a failed query. The socket works again once it is up.
                    log.warning(f"{interface} 내려가 있음. 다시 올라오면 이어서 받는다")
                    continue
                can_id, length, data = struct.unpack("=IB3x8s", frame)
                volts = decode(can_id, data[:length])
                if volts is None or flags & socket.MSG_DONTROUTE:  # DONTROUTE: sent by this computer, not the board
                    continue
                pub.publish(BatteryState(
                    header=Header(stamp=node.get_clock().now().to_msg()), voltage=volts, present=True,
                    # Not measured. The board temperature is not the battery's. status/health/technology: 0 = UNKNOWN
                    temperature=nan, current=nan, charge=nan, capacity=nan, design_capacity=nan, percentage=nan))
    except OSError as e:
        log.error(f"{interface} CAN 소켓 오류로 종료: {e.strerror} (errno {e.errno})")
        sys.exit(1)


if __name__ == "__main__":
    self_test() if "--self-test" in sys.argv else run_node()
