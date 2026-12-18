# Hardware table

Where each device is and how it connects.
Take ports, device names, speeds and IP addresses for code and config from here.
If a value is not here, do not guess. Ask the owner. When you confirm it, add it here.

- Detailed calibration values for motors, IMU and power board (gains, joint limits, protocol): `docs/REQUIREMENTS.md`, section "보정값" (Korean).
- Status column: `confirmed` = checked on the real device. `to check` = not checked yet.

## Onboard computer

| Item | Value | Status |
|---|---|---|
| Board | NVIDIA Jetson Orin, 8 cores, 16 GB RAM | to check: device tree says Orin Nano, specs match Orin NX 16 GB |
| OS | Ubuntu 24.04, L4T R39, ROS 2 Jazzy | confirmed (2026-12-17) |
| Storage | NVMe 128 GB | confirmed |
| Final control board | Decided around April 2027. Until then, do not use Jetson-only features (JetPack-only packages) | — |

## Devices

| Device | Model | Link | Device name · address | Speed · rate | Used by | Status |
|---|---|---|---|---|---|---|
| Joint motors ×12 | RobStride RS03 (hip_roll), RS04 (hip_pitch, knee_pitch) | USB-CAN ×4 (gs_usb) | `can2` FL ID 1/2/3, `can3` FR 4/5/6, `can4` RL 7/8/9, `can5` RR 10/11/12 | CAN 1 Mbit/s | control | confirmed |
| Power board | — | USB-CAN (gs_usb) | `can6`, board address 0xAA | CAN 941176 bit/s (not 1 Mbit/s) | control (`quad_power_bridge`) | confirmed. Who sets this speed: to check |
| Battery BMS | — | onboard CAN (SPI) | `can1` | CAN 250 kbit/s | not used now (BMS bug) | confirmed |
| IMU | INTH iAHRSv1 (CP2102 USB-UART) | USB-UART | `/dev/iahrs` (udev link) | 921600 baud, 250 Hz | control | confirmed. The udev rule is not in this repo |
| 3D LiDAR | Livox Mid-360S (built-in IMU) | Ethernet | IP TBD | TBD | SLAM | to check: IP, ROS driver support for Mid-360S |
| Depth camera | Intel RealSense D435if | USB 3.0 | TBD | TBD | vision | to check |
| Microphone, speaker | TBD | TBD (USB, 3.5 mm or Bluetooth) | TBD | — | VLN | to check (`aplay -l`, `arecord -l`) |
| E-stop | — | wired (no software) | — | — | — | to check: cuts at battery output or at power board |
| TP app device | tablet or PC (TBD) | robot Wi-Fi hotspot, rosbridge | — | — | operator | to check |

USB-CAN adapters get the names `can2`–`can6` from their serial numbers. The serial number list is in `docs/REQUIREMENTS.md`, "보정값". The final board needs new udev rules and a service that brings up CAN.

## To check

- The Jetson has the package `wit_ros2_imu` in `~/robot_ws`. Ask Chungmin: does SLAM use a WIT IMU? It is not in the table above.
- Livox LiDAR IP address and the host Ethernet settings.
- RealSense serial number, resolution and frame rate in use.
