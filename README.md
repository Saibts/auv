# Open-Frame Autonomous Underwater Vehicle (AUV) Simulator & GCS Cockpit

Comprehensive ROS 2 Jazzy simulation workspace for an open-frame 6-DOF Autonomous Underwater Vehicle (BlueROV2-style), featuring realistic subsea Gazebo Harmonic & Stonefish physical environments, full 6-thruster wrench allocation, sensor pipelines, computer vision tracking HUD, and a PyQt5 Ground Control Station (GCS) telemetry cockpit with autonomous depth-hold autopilot.

---

## Architecture Overview

```
                                      +------------------------+
                                      |   AUV GCS Panel (GUI)  |
                                      | (PyQt5 Cockpit + HUD)  |
                                      +-----------+------------+
                                                  |
                                                  | /cmd_vel (Twist)
                                                  v
+------------------------+          +-------------+------------+
| Gazebo Harmonic /      |          |     Thrust Allocator     |
| Stonefish Ocean World  | <------- |  (Pseudo-Inverse Matrix) |
+-----------+------------+          +--------------------------+
            |
            | /clock, /auv/camera/image_raw, /auv/imu, /model/open_frame_auv/odometry
            v
+-----------+------------+
| ros_gz_bridge &        | -------> /auv/depth, /auv/pressure (Depth Sensor Node)
| Telemetry Subscriptions| -------> Live GCS Video Stream + CV Target Tracking HUD
+------------------------+
```

---

## Features

- **High-Fidelity Subsea Simulation**:
  - Realistic underwater ocean world in Gazebo Harmonic with buoyancy, hydrodynamic drag, seabed topography, pipeline inspection targets, and docking pylons.
  - Stonefish simulation environment with wave shaders and real-time fluid dynamics.
- **6-DOF Thruster Dynamics & Allocation**:
  - 4 horizontal vectored thrusters (surge, sway, yaw) and 2 vertical thrusters (heave, roll).
  - Pseudo-inverse allocation mapping Cartesian force/torque wrenches to individual thruster setpoints with automatic saturation scaling.
- **Sensor Suite**:
  - Forward-looking tactical underwater camera (`sensor_msgs/msg/Image`).
  - 6-axis subsea IMU (`sensor_msgs/msg/Imu`).
  - Odometry & simulated hydrostatic depth/pressure sensor (`/auv/depth`, `/auv/pressure`).
- **Tactical GCS Cockpit & Autopilot**:
  - Real-time 3D telemetry display (X, Y, Depth, Heading, Roll/Pitch attitude, Speed).
  - Live 6-thruster power allocation monitor.
  - Closed-loop PID Autonomous Depth-Hold Autopilot with quick mission presets (Surface 0.5m, Navigation Gate 2.5m, Pipeline Survey 8.5m).
  - Real-time OpenCV target lock HUD detecting underwater pipelines and structures.
  - Dual control modes: Continuous Cruise & Hold-to-Run with full keyboard shortcut support (`WASD`, `QE`, `RF`, `X`, `Space`).
  - Camera locator/tracker (`FIND ROBOT`) and instant origin teleport (`RESET ROBOT`).

---

## Workspace Structure

```
auv_ws/
├── run_sim.sh                              # One-click launcher for Gazebo + GCS
├── src/
│   ├── open_frame_auv_description/         # Gazebo simulation, URDF model, meshes, worlds & GCS
│   │   ├── launch/                         # sim.launch.py, display.launch.py
│   │   ├── meshes/                         # STL meshes (chassis, tubes, thrusters, floats)
│   │   ├── scripts/                        # auv_gcs_panel.py, thrust_allocator.py, depth_sensor.py
│   │   ├── urdf/                           # open_frame_auv.urdf
│   │   └── worlds/                         # underwater.sdf
│   ├── open_frame_auv_stonefish/           # Stonefish simulation package
│   │   ├── scenarios/                      # ocean_world.scn, auv.scn
│   │   └── scripts/                        # thrust_allocator_stonefish.py
│   └── stonefish_ros2/                     # Stonefish ROS 2 interface package
└── .gitignore
```

---

## Prerequisites & Installation

- **OS**: Ubuntu 24.04 LTS
- **ROS Distro**: ROS 2 Jazzy Jalisco
- **Gazebo**: Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`)
- **Python Dependencies**:
  ```bash
  sudo apt install -y python3-pyqt5 python3-opencv python3-numpy
  ```

---

## Building the Workspace

```bash
cd ~/auv_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Running the Simulation

Run the simulation launcher script:
```bash
./run_sim.sh
```

Or launch via ROS 2:
```bash
ros2 launch open_frame_auv_description sim.launch.py gcs:=true
```

### Controls

| Action | GUI Button | Keyboard Shortcut |
| :--- | :--- | :--- |
| **Surge (Forward / Reverse)** | `⬆ FWD` / `⬇ REV` | `W` / `S` |
| **Sway (Strafe Left / Right)** | `⬅ Sway L` / `➡ Sway R` | `Q` / `E` |
| **Heave (Ascend / Descend)** | `▲ Ascend` / `▼ Descend` | `R` / `F` (or `Up` / `Down`) |
| **Yaw (Turn Left / Right)** | `↺ Yaw L` / `↻ Yaw R` | `A` / `D` |
| **Stop Motion** | `⏹ STOP` | `X` |
| **Emergency Thrust Cutoff** | `🛑 EMERGENCY STOP` | `Space` |
| **Focus & Follow Camera** | `🎯 FIND ROBOT` | — |
| **Respawn at Origin** | `🔄 RESET ROBOT` | — |
