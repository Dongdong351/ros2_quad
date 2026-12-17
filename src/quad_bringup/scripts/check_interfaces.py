#!/usr/bin/env python3
"""Check the ros2_control interfaces and /joint_states of a running quad launch. Prints OK or exits 1."""
import sys

import rclpy
from controller_manager_msgs.srv import ListHardwareInterfaces
from sensor_msgs.msg import JointState

TIMEOUT_S = 10.0
JOINTS = [f"{leg}_{j}" for leg in ("FL", "FR", "RL", "RR") for j in ("hip_roll", "hip_pitch", "knee_pitch")]


def fail(reason):
    print(f"FAIL: {reason}", file=sys.stderr)
    sys.exit(1)


def main():
    rclpy.init()
    node = rclpy.create_node("check_interfaces")

    client = node.create_client(ListHardwareInterfaces, "/controller_manager/list_hardware_interfaces")
    if not client.wait_for_service(timeout_sec=TIMEOUT_S):
        fail(f"service /controller_manager/list_hardware_interfaces not available after {TIMEOUT_S} s")
    future = client.call_async(ListHardwareInterfaces.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=TIMEOUT_S)
    if future.result() is None:
        fail(f"no response from list_hardware_interfaces within {TIMEOUT_S} s")
    command_names = [i.name for i in future.result().command_interfaces]
    state_names = [i.name for i in future.result().state_interfaces]

    received = []
    node.create_subscription(JointState, "/joint_states", received.append, 10)
    end = node.get_clock().now().nanoseconds + int(TIMEOUT_S * 1e9)
    while not received and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not received:
        fail(f"no /joint_states message within {TIMEOUT_S} s")

    checks = [
        (len(command_names) == 60, f"expected 60 command interfaces, got {len(command_names)}"),
        (len(state_names) == 99, f"expected 99 state interfaces, got {len(state_names)}"),
        ("FL_hip_roll/kp" in command_names and "RR_knee_pitch/kd" in command_names,
         "command interfaces FL_hip_roll/kp or RR_knee_pitch/kd missing"),
        ("FL_hip_roll/age" in state_names and "imu/orientation.w" in state_names,
         "state interfaces FL_hip_roll/age or imu/orientation.w missing"),
        (all(f"bus_{leg}/fault" in state_names for leg in ("FL", "FR", "RL", "RR")),
         "state interfaces bus_{FL,FR,RL,RR}/fault missing"),
        (set(received[0].name) == set(JOINTS), f"/joint_states names {sorted(received[0].name)} != 12 quad joints"),
    ]
    for ok, reason in checks:
        if not ok:
            fail(reason)
    print("OK")


if __name__ == "__main__":
    main()
