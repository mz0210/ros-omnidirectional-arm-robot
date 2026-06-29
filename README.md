# ROS-based Omnidirectional Mobile Manipulator System

> 基于树莓派4B与ROS的全向移动视觉机械臂系统

[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%204B-red)](https://www.raspberrypi.com/)
[![ROS](https://img.shields.io/badge/ROS-Melodic-brightgreen)](https://wiki.ros.org/melodic)
[![Python](https://img.shields.io/badge/Python-3.6+-blue)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)

A six-DOF omnidirectional mobile manipulator integrating **ROS distributed architecture**, **Mecanum wheel chassis**, **computer vision perception**, and **serial bus servo control**. The system achieves a full closed-loop from visual perception → task planning → motion control.

---

## System Architecture

```
┌─────────────────────────────────────────────┐
│          Application Layer                   │
│  PyQt5 GUI  │  Web Video Stream  │  Mobile APP│
│       rosbridge_websocket                     │
├─────────────────────────────────────────────┤
│          Planning Layer (ROS)                │
│  ┌──────────┬──────────┬────────────────┐   │
│  │ Vision   │ Task     │ Kinematics     │   │
│  │ color_   │ intelligent_  │ armpi_pro_ │   │
│  │ tracking │ grasp/transport │ kinematics│   │
│  │ face_    │ /palletizer    │ armpi_pro_ │   │
│  │ detect   │               │ common     │   │
│  │ visual_  │               │ (PID/IK)   │   │
│  │ patrol   │               │            │   │
│  └──────────┴───────────────┴────────────┘   │
├─────────────────────────────────────────────┤
│          Driver Layer                        │
│  chassis_control (I²C)  │  servo_driver (UART)│
├─────────────────────────────────────────────┤
│          Hardware                            │
│  Raspberry Pi 4B  │  Mecanum Chassis         │
│  USB Camera       │  6× Serial Bus Servos     │
└─────────────────────────────────────────────┘
```

## Key Features

### Mecanum Wheel Chassis Control
- Polar coordinate motion interface: `(velocity, direction, angular_rate)` — three-channel orthogonal decoupling
- Four-wheel velocity decomposition via inverse kinematics
- Step-based smooth acceleration: 30 mm/s per step, 50 ms interval, ≤0.06g acceleration
- I²C communication with encoder motor driver board (address: 0x34)

### Vision Perception Pipeline (Fan-Out Architecture)
- Unified vision backend (`visual_processing`) — single image processing instance serving multiple consumers
- **Color Tracking**: LAB color space thresholding (luminance-invariant) → contour detection → PID → IK → servo tracking
- **Line Following**: ROI 3-zone weighted averaging (near zone weight 0.5, far zone 0.2)
- **Face Detection**: OpenCV DNN + Caffe SSD model (confidence threshold > 0.6)
- **AprilTag Detection**: Tag ID recognition + pose estimation
- Result broadcasting via unified `Result` message at 16 fps

### Serial Bus Servo Control (4-Layer Abstraction)
| Layer | Module | Responsibility |
|-------|--------|----------------|
| Protocol | `hiwonder_servo_io` | SCS frame: 0x55 header + length + checksum, half-duplex GPIO direction switching |
| ROS Message | `SerialProxy` | Topic subscription, auto discovery (ID 1~25 ping scan) |
| Joint Mapping | `JointPositionController` | Pulse ↔ radian bidirectional mapping, auto flip detection |
| Task Scheduling | `ActionGroupRunner` | JSON action group parsing, ActionLib execution, cancel support |

### ROS Communication Patterns
| Scenario | Mode | Reason |
|----------|------|--------|
| Camera image, velocity commands | Topic | High-frequency async data flow |
| APP enter/exit mode, set target | Service | Request-response, need confirmation |
| Color thresholds, servo config | Parameter Server | Global shared configuration |
| Action group execution | ActionLib | Long-running task with progress feedback |

## Hardware Specifications

| Component | Specification |
|-----------|--------------|
| Main Controller | Raspberry Pi 4B (4GB RAM) |
| OS | Ubuntu 18.04 + ROS Melodic |
| Camera | USB 640×480 @ 30fps |
| Chassis | Mecanum wheel ×4, encoder motor ×4 |
| Motor Driver | I²C encoder motor driver board |
| Arm | 6-DOF serial bus servo (SCS protocol) |
| Servo Range | 0-1000 pulse (≈ 0-240°) |
| Power | 7.4V Li-Po battery |

## Repository Structure

```
ros-omnidirectional-arm-robot/
├── ros_ws/src/                    # ROS workspace (18 packages)
│   ├── chassis_control/           # Mecanum chassis driver
│   ├── color_tracking/            # Color-based object tracking
│   ├── face_detect/               # Face detection & following
│   ├── visual_patrol/             # Visual line following
│   ├── object_tracking/           # Real-time object tracking
│   ├── apriltag_detect/           # AprilTag detection
│   ├── intelligent_grasp/         # Intelligent grasping
│   ├── intelligent_transport/     # Autonomous transport
│   ├── intelligent_palletizer/    # Intelligent palletizing
│   ├── armpi_pro_bringup/         # System launch files
│   ├── armpi_pro_common/          # Common libs (PID, servo API)
│   ├── armpi_pro_kinematics/      # Inverse kinematics engine
│   ├── hiwonder_servo_driver/     # Servo serial driver
│   ├── hiwonder_servo_controllers/# Joint controllers + ActionGroup
│   ├── hiwonder_servo_msgs/       # Servo ROS message definitions
│   ├── visual_processing/         # Vision processing backend
│   ├── sensor/                    # Sensor drivers (LED, buzzer)
│   └── stick_control/             # PS2 joystick control
├── pc_software/                   # PyQt5 desktop GUI
│   ├── ArmPi.py                   # Main control panel
│   ├── BusServoControl.py         # Servo bus communication
│   ├── ServoCmd.py                # Servo command protocol
│   └── ActionGroups/              # Sample action group files
└── docs/                          # Documentation
    └── hardware_setup.md
```

## Quick Start

### Prerequisites
```bash
# On Raspberry Pi 4B with Ubuntu 18.04 + ROS Melodic
sudo apt-get install ros-melodic-rosbridge-server
sudo apt-get install ros-melodic-web-video-server
pip3 install smbus2 opencv-python numpy pyserial
```

### Build
```bash
cd ros_ws
catkin_make
source devel/setup.bash
```

### Launch
```bash
# Start base system (camera + websocket + app communication)
roslaunch armpi_pro_bringup start_dependence.launch

# Start chassis + servo drivers
roslaunch armpi_pro_bringup start_functions.launch

# Start a specific application (e.g., color tracking)
rosservice call /color_tracking/enter "{}"
rosservice call /color_tracking/set_target "data: 'red'"
rosservice call /color_tracking/set_running "data: true"
```

### PC Software
```bash
cd pc_software
python3 ArmPi.py
```

## Performance Metrics

| Metric | Value |
|--------|-------|
| Control cycle (chassis) | 50 ms |
| Control cycle (servo) | 10 ms |
| Vision processing rate | 16 fps |
| Color recognition accuracy | > 90% |
| Line following max speed | 100 mm/s |
| Smooth acceleration limit | ≤ 0.06g |
| Continuous runtime | 4+ hours |

## Technical Stack

**Languages**: Python3 (primary), C (kinematics library)

**Framework**: ROS Melodic (Topic/Service/ActionLib/Parameter Server)

**Perception**: OpenCV (LAB/HSV segmentation, morphological ops, contour detection, DNN inference)

**Control**: Mecanum inverse kinematics, DH forward kinematics, DLS inverse kinematics, S-curve interpolation, PID control

**Communication**: I²C (chassis), Serial half-duplex bus (servos), WebSocket (remote APP)

**GUI**: PyQt5 (desktop), web_video_server (web streaming)

## License

MIT License — see [LICENSE](LICENSE) file for details.

---

**Author**: Meng Haozhe  
**GitHub**: [@mz0210](https://github.com/mz0210)  
**Related Project**: [Six-Axis Robot Arm (STM32+FreeRTOS)](https://github.com/mz0210/six-axis-robot-arm)
