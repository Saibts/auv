#!/usr/bin/env python3
"""AUV Ground Control Station (GCS) & Telemetry Cockpit
Features:
- "FIND ROBOT" Gazebo camera locator & tracker
- "RESET ROBOT" respawn/teleport back to origin
- Real-time 3D Coordinates (X, Y, Depth, Speed)
- Live onboard camera feed with Computer Vision target/pipeline tracking HUD
- Real-time Depth, Pressure, and IMU (Roll, Pitch, Heading) Telemetry
- 6-Thruster live power and allocation monitor
- Autonomous Closed-Loop Depth-Hold Autopilot (PID controller)
- 6-DOF Manual control via on-screen buttons and direct keyboard shortcuts (WASD, QE, RF)
- Emergency Thruster Cutoff (E-Stop)
"""

import os
import sys
import math
import time
import subprocess
import threading
import numpy as np
import cv2

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QVBoxLayout,
    QHBoxLayout, QGridLayout, QGroupBox, QSlider, QDoubleSpinBox, QProgressBar,
    QCheckBox
)
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, Imu, FluidPressure
from std_msgs.msg import Float64
from nav_msgs.msg import Odometry

THRUSTER_NAMES = [
    'thruster_h_fwdport', 'thruster_h_fwdstbd',
    'thruster_h_aftport', 'thruster_h_aftstbd',
    'thruster_v_port', 'thruster_v_stbd'
]

THRUSTER_LABELS = ['H-Fwd-Port', 'H-Fwd-Stbd', 'H-Aft-Port', 'H-Aft-Stbd', 'V-Port', 'V-Stbd']


class AUVGCSNode(Node):
    """ROS 2 Node handling telemetry subscriptions and control publishing."""
    def __init__(self):
        super().__init__('auv_gcs_panel')

        # Telemetry State
        self.latest_image = None
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = -2.0
        self.speed_mps = 0.0
        self.depth = 2.0
        self.pressure_kpa = 101.3
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0
        self.thruster_thrusts = {name: 0.0 for name in THRUSTER_NAMES}

        # Control State
        self.speed_multiplier = 0.6
        self.cmd_linear_x = 0.0
        self.cmd_linear_y = 0.0
        self.cmd_linear_z = 0.0
        self.cmd_angular_z = 0.0

        # Autopilot State
        self.depth_hold_enabled = False
        self.target_depth = 2.5
        self.pid_kp = 1.2
        self.pid_ki = 0.05
        self.pid_kd = 0.8
        self.integral_error = 0.0
        self.prev_error = 0.0
        self.last_pid_time = time.time()

        # CV Mode State
        self.cv_tracking_enabled = True

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscriptions
        self.create_subscription(Image, '/auv/camera/image_raw', self.on_image, 5)
        self.create_subscription(Float64, '/auv/depth', self.on_depth, 10)
        self.create_subscription(FluidPressure, '/auv/pressure', self.on_pressure, 10)
        self.create_subscription(Imu, '/auv/imu', self.on_imu, 10)
        self.create_subscription(Odometry, '/model/open_frame_auv/odometry', self.on_odom, 10)

        for name in THRUSTER_NAMES:
            topic = f'/model/open_frame_auv/joint/{name}_joint/cmd_thrust'
            self.create_subscription(Float64, topic, lambda msg, n=name: self.on_thruster(n, msg.data), 10)

        # 20 Hz Command Loop
        self.cmd_timer = self.create_timer(0.05, self.publish_control_loop)

    def on_odom(self, msg: Odometry):
        self.pos_x = msg.pose.pose.position.x
        self.pos_y = msg.pose.pose.position.y
        self.pos_z = msg.pose.pose.position.z
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        vz = msg.twist.twist.linear.z
        self.speed_mps = math.sqrt(vx * vx + vy * vy + vz * vz)

    def on_image(self, msg: Image):
        try:
            if msg.encoding in ['rgb8', 'bgr8']:
                h, w = msg.height, msg.width
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                if msg.encoding == 'rgb8':
                    self.latest_image = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                else:
                    self.latest_image = img
        except Exception:
            pass

    def on_depth(self, msg: Float64):
        self.depth = msg.data

    def on_pressure(self, msg: FluidPressure):
        self.pressure_kpa = msg.fluid_pressure / 1000.0

    def on_imu(self, msg: Imu):
        q = msg.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(np.clip(sinp, -1.0, 1.0))

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.roll_deg = math.degrees(roll)
        self.pitch_deg = math.degrees(pitch)
        self.yaw_deg = (math.degrees(yaw) + 360.0) % 360.0

    def on_thruster(self, name: str, thrust: float):
        self.thruster_thrusts[name] = thrust

    def publish_control_loop(self):
        msg = Twist()
        msg.linear.x = self.cmd_linear_x * self.speed_multiplier
        msg.linear.y = self.cmd_linear_y * self.speed_multiplier
        msg.angular.z = self.cmd_angular_z * self.speed_multiplier

        now = time.time()
        dt = max(now - self.last_pid_time, 0.001)
        self.last_pid_time = now

        if self.depth_hold_enabled:
            error = self.depth - self.target_depth
            self.integral_error = np.clip(self.integral_error + error * dt, -5.0, 5.0)
            derivative = (error - self.prev_error) / dt
            self.prev_error = error

            heave_cmd = (self.pid_kp * error + self.pid_ki * self.integral_error + self.pid_kd * derivative)
            msg.linear.z = float(np.clip(heave_cmd, -1.0, 1.0))
        else:
            msg.linear.z = self.cmd_linear_z * self.speed_multiplier
            self.integral_error = 0.0
            self.prev_error = 0.0

        self.cmd_pub.publish(msg)

    def emergency_stop(self):
        self.cmd_linear_x = 0.0
        self.cmd_linear_y = 0.0
        self.cmd_linear_z = 0.0
        self.cmd_angular_z = 0.0
        self.depth_hold_enabled = False
        msg = Twist()
        self.cmd_pub.publish(msg)


class AUVGCSWindow(QMainWindow):
    """Modern Dark Marine Cockpit Dashboard."""
    def __init__(self, node: AUVGCSNode):
        super().__init__()
        self.node = node
        self.setWindowTitle("AUV Deep-Sea Ground Control Station & Mission Telemetry")
        self.resize(1260, 820)
        self.setStyleSheet("""
            QMainWindow { background-color: #0c141f; }
            QWidget { color: #d6e2ee; font-family: 'DejaVu Sans', sans-serif; }
            QGroupBox {
                border: 1px solid #1a3652;
                border-radius: 8px;
                margin-top: 1.1em;
                font-weight: bold;
                color: #45b7e8;
                padding-top: 8px;
                background-color: #101c2b;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 14px;
                padding: 0 5px;
            }
            QPushButton {
                background-color: #1a344d;
                border: 1px solid #28557d;
                border-radius: 5px;
                padding: 7px;
                font-weight: bold;
                color: #e0f0ff;
            }
            QPushButton:hover {
                background-color: #244b70;
                border-color: #3880bd;
            }
            QPushButton:pressed {
                background-color: #15293d;
            }
            QLabel { font-size: 11pt; }
            QProgressBar {
                border: 1px solid #224466;
                border-radius: 4px;
                text-align: center;
                background-color: #0b1520;
                color: #ffffff;
                font-size: 9pt;
            }
            QProgressBar::chunk {
                background-color: #00a8e8;
                border-radius: 3px;
            }
        """)

        self.is_recording = False
        self.recorder_writer = None
        self.record_filename = None

        self.init_ui()

        # Update Timer (30 Hz)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_telemetry)
        self.timer.start(33)

    def init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        outer_layout = QVBoxLayout(main_widget)

        # ================= TOP BANNER: FIND ROBOT & GLOBAL POSITION =================
        top_bar = QHBoxLayout()

        self.btn_find_robot = QPushButton("🎯 FIND ROBOT (Focus & Follow Camera)")
        self.btn_find_robot.setStyleSheet("""
            background-color: #0077b6;
            color: #ffffff;
            font-size: 12pt;
            font-weight: bold;
            padding: 9px 16px;
            border: 2px solid #00b4d8;
            border-radius: 6px;
        """)
        self.btn_find_robot.clicked.connect(self.find_robot_in_gazebo)
        top_bar.addWidget(self.btn_find_robot)

        self.btn_reset_robot = QPushButton("🔄 RESET ROBOT TO SPAWN")
        self.btn_reset_robot.setStyleSheet("""
            background-color: #d48b00;
            color: #ffffff;
            font-size: 11pt;
            font-weight: bold;
            padding: 9px 14px;
            border-radius: 6px;
        """)
        self.btn_reset_robot.clicked.connect(self.reset_robot_pose)
        top_bar.addWidget(self.btn_reset_robot)

        self.lbl_coords = QLabel("AUV Location: X: 0.00m | Y: 0.00m | Depth: 2.00m (Speed: 0.0 m/s)")
        self.lbl_coords.setStyleSheet("""
            background-color: #0d2238;
            border: 1px solid #1c4b78;
            border-radius: 6px;
            padding: 8px 15px;
            font-size: 11pt;
            font-weight: bold;
            color: #48cae4;
        """)
        top_bar.addWidget(self.lbl_coords, stretch=1)

        outer_layout.addLayout(top_bar)

        # Main Layout (Left + Right Columns)
        content_layout = QHBoxLayout()

        # ================= LEFT COLUMN: VIDEO STREAM & CV HUD =================
        left_box = QVBoxLayout()

        cam_group = QGroupBox("TACTICAL ONBOARD CAMERA & COMPUTER VISION TRACKER")
        cam_layout = QVBoxLayout(cam_group)

        self.video_label = QLabel()
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setMinimumSize(640, 480)
        self.video_label.setStyleSheet("background-color: #050b12; border: 2px solid #1a3854; border-radius: 6px;")
        cam_layout.addWidget(self.video_label)

        # Vision Controls Bar
        vis_controls = QHBoxLayout()
        self.cb_cv = QCheckBox("Enable Underwater Target / Pipeline Tracking")
        self.cb_cv.setChecked(True)
        self.cb_cv.setStyleSheet("color: #38d39f; font-weight: bold;")
        self.cb_cv.toggled.connect(self.on_cv_toggled)
        vis_controls.addWidget(self.cb_cv)

        self.btn_snapshot = QPushButton("📸 Save Camera Snapshot")
        self.btn_snapshot.clicked.connect(self.save_snapshot)
        vis_controls.addWidget(self.btn_snapshot)

        self.btn_record = QPushButton("⏺ Record Video")
        self.btn_record.setStyleSheet("""
            background-color: #7b1fa2;
            color: #ffffff;
            font-weight: bold;
            padding: 6px 12px;
            border-radius: 4px;
        """)
        self.btn_record.clicked.connect(self.toggle_recording)
        vis_controls.addWidget(self.btn_record)

        cam_layout.addLayout(vis_controls)
        left_box.addWidget(cam_group)

        # Quick Mission Presets
        preset_group = QGroupBox("MISSION DEPTH PRESETS")
        preset_layout = QHBoxLayout(preset_group)

        btn_surf = QPushButton("⬆ Surface (0.5m)")
        btn_surf.clicked.connect(lambda: self.set_preset_depth(0.5))
        preset_layout.addWidget(btn_surf)

        btn_gate = QPushButton("🎯 Navigation Gate (2.5m)")
        btn_gate.clicked.connect(lambda: self.set_preset_depth(2.5))
        preset_layout.addWidget(btn_gate)

        btn_pipe = QPushButton("🔍 Pipeline Survey (8.5m)")
        btn_pipe.clicked.connect(lambda: self.set_preset_depth(8.5))
        preset_layout.addWidget(btn_pipe)

        left_box.addWidget(preset_group)
        content_layout.addLayout(left_box, stretch=3)

        # ================= RIGHT COLUMN: TELEMETRY & CONTROLS =================
        right_box = QVBoxLayout()

        # Telemetry Box
        telem_group = QGroupBox("VEHICLE TELEMETRY & ATTITUDE")
        telem_layout = QGridLayout(telem_group)

        self.lbl_depth = QLabel("Depth: 0.00 m")
        self.lbl_depth.setStyleSheet("font-size: 14pt; font-weight: bold; color: #00d2ff;")
        telem_layout.addWidget(self.lbl_depth, 0, 0)

        self.lbl_pressure = QLabel("Pressure: 101.3 kPa")
        self.lbl_pressure.setStyleSheet("font-size: 11pt; color: #8ecae6;")
        telem_layout.addWidget(self.lbl_pressure, 0, 1)

        self.lbl_rpy = QLabel("Roll: 0.0° | Pitch: 0.0°")
        self.lbl_rpy.setStyleSheet("font-size: 10pt; color: #a0c4e2;")
        telem_layout.addWidget(self.lbl_rpy, 1, 0)

        self.lbl_heading = QLabel("Heading: 000°")
        self.lbl_heading.setStyleSheet("font-size: 12pt; font-weight: bold; color: #ffd166;")
        telem_layout.addWidget(self.lbl_heading, 1, 1)

        right_box.addWidget(telem_group)

        # Autopilot Box (Closed Loop Depth Hold)
        ap_group = QGroupBox("NOVELTY: CLOSED-LOOP AUTONOMOUS DEPTH-HOLD")
        ap_layout = QGridLayout(ap_group)

        self.cb_depth_hold = QCheckBox("ENGAGE DEPTH-HOLD PID")
        self.cb_depth_hold.setStyleSheet("font-size: 11pt; font-weight: bold; color: #06d6a0;")
        self.cb_depth_hold.toggled.connect(self.on_depth_hold_toggled)
        ap_layout.addWidget(self.cb_depth_hold, 0, 0, 1, 2)

        ap_layout.addWidget(QLabel("Target Depth (m):"), 1, 0)
        self.spin_target_depth = QDoubleSpinBox()
        self.spin_target_depth.setRange(0.2, 9.8)
        self.spin_target_depth.setSingleStep(0.5)
        self.spin_target_depth.setValue(2.5)
        self.spin_target_depth.setStyleSheet("background-color: #1a324a; color: white; padding: 4px; font-size: 11pt;")
        self.spin_target_depth.valueChanged.connect(self.on_target_depth_changed)
        ap_layout.addWidget(self.spin_target_depth, 1, 1)

        right_box.addWidget(ap_group)

        # 6-Thruster Monitor Box
        thr_group = QGroupBox("6-DOF THRUSTER POWER ALLOCATION")
        thr_layout = QGridLayout(thr_group)
        self.thr_bars = {}

        for idx, (name, label) in enumerate(zip(THRUSTER_NAMES, THRUSTER_LABELS)):
            thr_layout.addWidget(QLabel(f"{label}:"), idx, 0)
            bar = QProgressBar()
            bar.setRange(0, 100)
            bar.setValue(50)
            bar.setFormat("%v N")
            thr_layout.addWidget(bar, idx, 1)
            self.thr_bars[name] = bar

        right_box.addWidget(thr_group)

        # 6-DOF Manual Directional Controls
        ctrl_group = QGroupBox("MANUAL THRUST CONTROL (GUI & Keyboard WASD/QE/RF/X)")
        ctrl_layout = QGridLayout(ctrl_group)

        # Speed & Mode Controls
        speed_layout = QHBoxLayout()
        speed_layout.addWidget(QLabel("Speed Scale:"))
        self.slider_speed = QSlider(Qt.Horizontal)
        self.slider_speed.setRange(20, 100)
        self.slider_speed.setValue(60)
        self.slider_speed.valueChanged.connect(self.on_speed_changed)
        speed_layout.addWidget(self.slider_speed)
        self.lbl_speed_val = QLabel("60%")
        speed_layout.addWidget(self.lbl_speed_val)

        self.cb_hold_mode = QCheckBox("Hold-to-Run (Release Stops)")
        self.cb_hold_mode.setToolTip("When checked: hold button/key to move, release to stop.\nWhen unchecked (default): click button to cruise, click STOP (X) to halt.")
        self.cb_hold_mode.setStyleSheet("color: #48cae4; font-weight: bold; margin-left: 8px;")
        speed_layout.addWidget(self.cb_hold_mode)

        ctrl_layout.addLayout(speed_layout, 0, 0, 1, 3)

        # Active Status Banner
        self.lbl_active_cmd = QLabel("Active Command: IDLE (Thrusters Off)")
        self.lbl_active_cmd.setStyleSheet("background-color: #0b1a29; color: #38d39f; font-weight: bold; padding: 6px; border: 1px solid #1a3c5a; border-radius: 4px;")
        self.lbl_active_cmd.setAlignment(Qt.AlignCenter)
        ctrl_layout.addWidget(self.lbl_active_cmd, 1, 0, 1, 3)

        # Row 2: Ascend, FWD, Yaw L
        btn_ascend = QPushButton("▲ Ascend (R)")
        self.setup_btn_action(btn_ascend, 'z', 1.0)
        ctrl_layout.addWidget(btn_ascend, 2, 0)

        btn_fwd = QPushButton("⬆ FWD (W)")
        btn_fwd.setStyleSheet("background-color: #0077b6; color: white; font-weight: bold; padding: 9px;")
        self.setup_btn_action(btn_fwd, 'x', 1.0)
        ctrl_layout.addWidget(btn_fwd, 2, 1)

        btn_turn_l = QPushButton("↺ Yaw L (A)")
        self.setup_btn_action(btn_turn_l, 'yaw', 1.0)
        ctrl_layout.addWidget(btn_turn_l, 2, 2)

        # Row 3: Sway L, STOP, Sway R
        btn_strafe_l = QPushButton("⬅ Sway L (Q)")
        self.setup_btn_action(btn_strafe_l, 'y', 1.0)
        ctrl_layout.addWidget(btn_strafe_l, 3, 0)

        btn_stop = QPushButton("⏹ STOP (X)")
        btn_stop.setStyleSheet("background-color: #e65100; color: white; font-weight: bold; padding: 9px; font-size: 11pt;")
        btn_stop.clicked.connect(self.stop_motion)
        ctrl_layout.addWidget(btn_stop, 3, 1)

        btn_strafe_r = QPushButton("➡ Sway R (E)")
        self.setup_btn_action(btn_strafe_r, 'y', -1.0)
        ctrl_layout.addWidget(btn_strafe_r, 3, 2)

        # Row 4: Descend, REV, Yaw R
        btn_descend = QPushButton("▼ Descend (F)")
        self.setup_btn_action(btn_descend, 'z', -1.0)
        ctrl_layout.addWidget(btn_descend, 4, 0)

        btn_rev = QPushButton("⬇ REV (S)")
        btn_rev.setStyleSheet("background-color: #0077b6; color: white; font-weight: bold; padding: 9px;")
        self.setup_btn_action(btn_rev, 'x', -1.0)
        ctrl_layout.addWidget(btn_rev, 4, 1)

        btn_turn_r = QPushButton("↻ Yaw R (D)")
        self.setup_btn_action(btn_turn_r, 'yaw', -1.0)
        ctrl_layout.addWidget(btn_turn_r, 4, 2)

        # Row 5: Emergency Stop
        self.btn_estop = QPushButton("🛑 EMERGENCY THRUST STOP (Space)")
        self.btn_estop.setStyleSheet("""
            background-color: #d90429;
            color: white;
            font-size: 12pt;
            font-weight: bold;
            padding: 10px;
            border-radius: 6px;
        """)
        self.btn_estop.clicked.connect(self.emergency_stop)
        ctrl_layout.addWidget(self.btn_estop, 5, 0, 1, 3)

        right_box.addWidget(ctrl_group)
        content_layout.addLayout(right_box, stretch=2)

        outer_layout.addLayout(content_layout)

    def setup_btn_action(self, btn: QPushButton, axis: str, val: float):
        btn.clicked.connect(lambda: self.on_btn_clicked(axis, val))
        btn.pressed.connect(lambda: self.on_btn_pressed(axis, val))
        btn.released.connect(lambda: self.on_btn_released(axis, val))

    def on_btn_clicked(self, axis: str, val: float):
        if not self.cb_hold_mode.isChecked():
            self.set_axis(axis, val)

    def on_btn_pressed(self, axis: str, val: float):
        if self.cb_hold_mode.isChecked():
            self.set_axis(axis, val)

    def on_btn_released(self, axis: str, val: float):
        if self.cb_hold_mode.isChecked():
            self.set_axis(axis, 0.0)

    def find_robot_in_gazebo(self):
        """Send command to Gazebo GUI to focus and follow the robot."""
        self.btn_find_robot.setText("🎯 Locating Robot...")
        try:
            # Fly Gazebo camera to robot
            subprocess.Popen([
                "gz", "service", "-s", "/gui/move_to",
                "--reqtype", "gz.msgs.StringMsg",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "1500",
                "--req", 'data: "open_frame_auv"'
            ])
            # Set follow
            subprocess.Popen([
                "gz", "service", "-s", "/gui/follow",
                "--reqtype", "gz.msgs.StringMsg",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "1500",
                "--req", 'data: "open_frame_auv"'
            ])
        except Exception:
            pass
        QTimer.singleShot(1500, lambda: self.btn_find_robot.setText("🎯 FIND ROBOT (Focus & Follow Camera)"))

    def reset_robot_pose(self):
        """Teleport robot back to initial spawn point (x=0, y=0, z=-2.0m)."""
        self.btn_reset_robot.setText("🔄 Resetting...")
        self.stop_motion()
        try:
            subprocess.Popen([
                "gz", "service", "-s", "/world/underwater/set_pose",
                "--reqtype", "gz.msgs.Pose",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "1500",
                "--req", 'name: "open_frame_auv", position: {x: 0.0, y: 0.0, z: -2.0}, orientation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}'
            ])
        except Exception:
            pass
        # Also center camera on it
        QTimer.singleShot(500, self.find_robot_in_gazebo)
        QTimer.singleShot(1500, lambda: self.btn_reset_robot.setText("🔄 RESET ROBOT TO SPAWN"))

    def set_axis(self, axis: str, val: float):
        if axis == 'x':
            self.node.cmd_linear_x = val
        elif axis == 'y':
            self.node.cmd_linear_y = val
        elif axis == 'z':
            if val != 0.0:
                self.cb_depth_hold.setChecked(False)
            self.node.cmd_linear_z = val
        elif axis == 'yaw':
            self.node.cmd_angular_z = val

        self.node.publish_control_loop()
        self.update_active_cmd_label()

    def stop_motion(self):
        self.node.cmd_linear_x = 0.0
        self.node.cmd_linear_y = 0.0
        self.node.cmd_linear_z = 0.0
        self.node.cmd_angular_z = 0.0
        self.cb_depth_hold.setChecked(False)
        self.node.emergency_stop()
        self.update_active_cmd_label("IDLE (STOPPED)")

    def emergency_stop(self):
        self.node.emergency_stop()
        self.cb_depth_hold.setChecked(False)
        self.update_active_cmd_label("EMERGENCY STOPPED")

    def update_active_cmd_label(self, custom_text=None):
        if custom_text:
            self.lbl_active_cmd.setText(f"Active Command: {custom_text}")
            return
        if self.node.depth_hold_enabled:
            self.lbl_active_cmd.setText(f"Active Command: ⚓ AUTOPILOT DEPTH-HOLD ({self.node.target_depth:.1f}m)")
            return
        cmds = []
        spd = int(self.node.speed_multiplier * 100)
        if self.node.cmd_linear_x > 0:
            cmds.append(f"FWD {spd}%")
        elif self.node.cmd_linear_x < 0:
            cmds.append(f"REV {spd}%")
        if self.node.cmd_linear_y > 0:
            cmds.append(f"SWAY-L {spd}%")
        elif self.node.cmd_linear_y < 0:
            cmds.append(f"SWAY-R {spd}%")
        if self.node.cmd_linear_z > 0:
            cmds.append(f"ASCEND {spd}%")
        elif self.node.cmd_linear_z < 0:
            cmds.append(f"DESCEND {spd}%")
        if self.node.cmd_angular_z > 0:
            cmds.append(f"YAW-L {spd}%")
        elif self.node.cmd_angular_z < 0:
            cmds.append(f"YAW-R {spd}%")

        if cmds:
            self.lbl_active_cmd.setText("Active Command: " + " + ".join(cmds))
        else:
            self.lbl_active_cmd.setText("Active Command: IDLE (Thrusters Off)")

    def on_speed_changed(self, val: int):
        self.node.speed_multiplier = val / 100.0
        self.lbl_speed_val.setText(f"{val}%")
        self.node.publish_control_loop()
        self.update_active_cmd_label()

    def on_cv_toggled(self, checked: bool):
        self.node.cv_tracking_enabled = checked

    def on_depth_hold_toggled(self, checked: bool):
        self.node.depth_hold_enabled = checked
        if checked:
            self.node.target_depth = self.spin_target_depth.value()
            self.node.integral_error = 0.0
            self.node.prev_error = 0.0
        self.node.publish_control_loop()
        self.update_active_cmd_label()

    def on_target_depth_changed(self, val: float):
        self.node.target_depth = val
        if self.node.depth_hold_enabled:
            self.node.integral_error = 0.0
            self.node.publish_control_loop()
            self.update_active_cmd_label()

    def set_preset_depth(self, depth: float):
        self.spin_target_depth.setValue(depth)
        self.cb_depth_hold.setChecked(True)
        self.node.target_depth = depth
        self.node.depth_hold_enabled = True
        self.node.integral_error = 0.0
        self.node.prev_error = 0.0
        self.node.publish_control_loop()
        self.update_active_cmd_label()

    def save_snapshot(self):
        if self.node.latest_image is not None:
            save_dir = "/home/sailakshmi/auv_ws"
            fname = os.path.join(save_dir, f"auv_snapshot_{int(time.time())}.jpg")
            cv2.imwrite(fname, self.node.latest_image)
            self.btn_snapshot.setText("✓ Snapshot Saved!")
            QTimer.singleShot(2000, lambda: self.btn_snapshot.setText("📸 Save Camera Snapshot"))
        else:
            self.btn_snapshot.setText("⚠️ Waiting for Camera...")
            QTimer.singleShot(2000, lambda: self.btn_snapshot.setText("📸 Save Camera Snapshot"))

    def toggle_recording(self):
        if not self.is_recording:
            if self.node.latest_image is None:
                self.btn_record.setText("⚠️ No Camera Signal")
                QTimer.singleShot(2000, self.reset_record_btn_style)
                return
            save_dir = "/home/sailakshmi/auv_ws"
            self.record_filename = os.path.join(save_dir, f"auv_recording_{int(time.time())}.mp4")
            h, w = self.node.latest_image.shape[:2]
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self.recorder_writer = cv2.VideoWriter(self.record_filename, fourcc, 20.0, (w, h))
            self.is_recording = True
            self.btn_record.setText("⏹ Stop Recording")
            self.btn_record.setStyleSheet("background-color: #d90429; color: white; font-weight: bold; padding: 6px 12px; border-radius: 4px;")
        else:
            self.is_recording = False
            if self.recorder_writer is not None:
                self.recorder_writer.release()
                self.recorder_writer = None
            self.btn_record.setText("✓ Video Saved!")
            self.btn_record.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold; padding: 6px 12px; border-radius: 4px;")
            QTimer.singleShot(2500, self.reset_record_btn_style)

    def reset_record_btn_style(self):
        self.btn_record.setText("⏺ Record Video")
        self.btn_record.setStyleSheet("background-color: #7b1fa2; color: white; font-weight: bold; padding: 6px 12px; border-radius: 4px;")

    def process_cv_hud(self, frame):
        """Underwater Computer Vision pipeline: detects subsea pipeline & gate targets."""
        hud = frame.copy()
        h, w, _ = hud.shape

        cx, cy = w // 2, h // 2
        cv2.line(hud, (cx - 25, cy), (cx + 25, cy), (0, 255, 200), 1)
        cv2.line(hud, (cx, cy - 25), (cx, cy + 25), (0, 255, 200), 1)
        cv2.circle(hud, (cx, cy), 15, (0, 255, 200), 1)

        if self.node.cv_tracking_enabled:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

            lower_orange = np.array([8, 120, 100])
            upper_orange = np.array([28, 255, 255])
            mask_pipe = cv2.inRange(hsv, lower_orange, upper_orange)

            lower_green = np.array([35, 80, 80])
            upper_green = np.array([85, 255, 255])
            mask_gate = cv2.inRange(hsv, lower_green, upper_green)

            combined_mask = cv2.bitwise_or(mask_pipe, mask_gate)
            contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            target_found = False
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area > 450:
                    x, y, bw, bh = cv2.boundingRect(cnt)
                    tcx, tcy = x + bw // 2, y + bh // 2
                    target_found = True

                    cv2.rectangle(hud, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
                    cv2.circle(hud, (tcx, tcy), 5, (0, 0, 255), -1)
                    cv2.line(hud, (cx, cy), (tcx, tcy), (0, 255, 255), 1)

                    dx = tcx - cx
                    dy = tcy - cy

                    cv2.putText(hud, f"TARGET LOCKED [AREA: {int(area)}]", (x, max(y - 8, 15)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
                    cv2.putText(hud, f"OFFSET: X={dx:+d}px Y={dy:+d}px", (x, y + bh + 16),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
                    break

            status_text = "AI TRACKER: TARGET LOCKED" if target_found else "AI TRACKER: SCANNING SEABED..."
            color = (0, 255, 0) if target_found else (200, 200, 200)
            cv2.putText(hud, status_text, (15, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        hud_bar = f"DEPTH: {self.node.depth:.2f}m | HDG: {self.node.yaw_deg:03.0f} | PITCH: {self.node.pitch_deg:+.1f}"
        cv2.putText(hud, hud_bar, (15, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        return hud

    def update_telemetry(self):
        # Update Top Location Banner
        self.lbl_coords.setText(
            f"AUV Location: X: {self.node.pos_x:+.2f}m | Y: {self.node.pos_y:+.2f}m | Depth: {self.node.depth:.2f}m | Speed: {self.node.speed_mps:.2f} m/s"
        )

        # Update Video Stream
        if self.node.latest_image is not None:
            processed = self.process_cv_hud(self.node.latest_image)
            if self.is_recording and self.recorder_writer is not None:
                self.recorder_writer.write(processed)
            rgb = cv2.cvtColor(processed, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            bytes_per_line = ch * w
            qimg = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
            self.video_label.setPixmap(QPixmap.fromImage(qimg).scaled(
                self.video_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            ))
        else:
            self.video_label.setText("NO CAMERA SIGNAL - WAITING FOR GAZEBO...")

        # Update Telemetry Labels
        self.lbl_depth.setText(f"Depth: {self.node.depth:.2f} m")
        self.lbl_pressure.setText(f"Pressure: {self.node.pressure_kpa:.1f} kPa")
        self.lbl_rpy.setText(f"Roll: {self.node.roll_deg:+.1f}° | Pitch: {self.node.pitch_deg:+.1f}°")
        self.lbl_heading.setText(f"Heading: {self.node.yaw_deg:03.0f}°")

        # Update Thruster Bars
        for name, bar in self.thr_bars.items():
            val = self.node.thruster_thrusts.get(name, 0.0)
            pct = int(np.clip((val + 30.0) / 65.0 * 100, 0, 100))
            bar.setValue(pct)
            bar.setFormat(f"{val:+.1f} N")

    # ================= KEYBOARD CONTROLS =================
    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        key = event.key()
        if key == Qt.Key_W:
            self.set_axis('x', 1.0)
        elif key == Qt.Key_S:
            self.set_axis('x', -1.0)
        elif key == Qt.Key_A:
            self.set_axis('yaw', 1.0)
        elif key == Qt.Key_D:
            self.set_axis('yaw', -1.0)
        elif key == Qt.Key_Q:
            self.set_axis('y', 1.0)
        elif key == Qt.Key_E:
            self.set_axis('y', -1.0)
        elif key == Qt.Key_R or key == Qt.Key_Up:
            self.set_axis('z', 1.0)
        elif key == Qt.Key_F or key == Qt.Key_Down:
            self.set_axis('z', -1.0)
        elif key == Qt.Key_X:
            self.stop_motion()
        elif key == Qt.Key_Space:
            self.emergency_stop()
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if self.cb_hold_mode.isChecked():
            key = event.key()
            if key in [Qt.Key_W, Qt.Key_S]:
                self.set_axis('x', 0.0)
            elif key in [Qt.Key_A, Qt.Key_D]:
                self.set_axis('yaw', 0.0)
            elif key in [Qt.Key_Q, Qt.Key_E]:
                self.set_axis('y', 0.0)
            elif key in [Qt.Key_R, Qt.Key_F, Qt.Key_Up, Qt.Key_Down]:
                self.set_axis('z', 0.0)
        super().keyReleaseEvent(event)


def main():
    rclpy.init()
    node = AUVGCSNode()

    # Dedicated thread for ROS 2 execution
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    app = QApplication(sys.argv)
    window = AUVGCSWindow(node)
    window.show()

    # Automatically find the robot on startup after 1.8 seconds
    QTimer.singleShot(1800, window.find_robot_in_gazebo)

    try:
        app.exec_()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if hasattr(window, 'recorder_writer') and window.recorder_writer is not None:
            window.recorder_writer.release()
        node.emergency_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
