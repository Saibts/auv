#!/usr/bin/env python3
"""Simulation Recorder: Captures high-clarity 1080p desktop video and onboard tactical camera during an automated AUV mission."""

import os
import sys
import time
import signal
import subprocess
import threading
import numpy as np
import cv2
import mss

# ROS 2 imports
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Float64


class SimulationMissionCommander(Node):
    def __init__(self):
        super().__init__('sim_mission_commander')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.depth_sub = self.create_subscription(Float64, '/auv/depth', self.on_depth, 10)
        self.cam_sub = self.create_subscription(Image, '/auv/camera/image_raw', self.on_image, 10)

        self.current_depth = 2.0
        self.latest_image = None
        self.running = True

    def on_depth(self, msg: Float64):
        self.current_depth = msg.data

    def on_image(self, msg: Image):
        try:
            h, w = msg.height, msg.width
            if msg.encoding in ['rgb8', 'bgr8']:
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                if msg.encoding == 'rgb8':
                    self.latest_image = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                else:
                    self.latest_image = img
        except Exception:
            pass

    def send_cmd(self, lx=0.0, ly=0.0, lz=0.0, az=0.0):
        msg = Twist()
        msg.linear.x = float(lx)
        msg.linear.y = float(ly)
        msg.linear.z = float(lz)
        msg.angular.z = float(az)
        self.cmd_pub.publish(msg)


def run_mission_sequence(commander: SimulationMissionCommander):
    """Executes an engaging AUV mission demonstrating full 6-DOF controls and CV tracking."""
    print(">>> MISSION: T+0s to T+3s - Systems Online & Camera Focus...")
    for _ in range(30):
        if not commander.running:
            return
        commander.send_cmd(0.0, 0.0, 0.0, 0.0)
        time.sleep(0.1)

    print(">>> MISSION: T+3s to T+9s - Forward Surge (Cruising to Pipeline)...")
    for _ in range(60):
        if not commander.running:
            return
        commander.send_cmd(lx=0.85, ly=0.0, lz=0.0, az=0.0)
        time.sleep(0.1)

    print(">>> MISSION: T+9s to T+15s - Yaw Pivot & Seabed Reef Scan...")
    for _ in range(60):
        if not commander.running:
            return
        commander.send_cmd(lx=0.3, ly=0.0, lz=0.0, az=-0.6)
        time.sleep(0.1)

    print(">>> MISSION: T+15s to T+22s - Subsea Descent towards Pipeline (z=-6.5m)...")
    for _ in range(70):
        if not commander.running:
            return
        # Negative Z thrust causes AUV to descend deeper
        err = commander.current_depth - 6.5
        heave = float(np.clip(err * 0.8, -1.0, 1.0))
        commander.send_cmd(lx=0.2, ly=0.0, lz=heave, az=0.0)
        time.sleep(0.1)

    print(">>> MISSION: T+22s to T+28s - Pipeline Inspection Survey Cruise...")
    for _ in range(60):
        if not commander.running:
            return
        err = commander.current_depth - 6.5
        heave = float(np.clip(err * 0.8, -1.0, 1.0))
        commander.send_cmd(lx=0.6, ly=0.0, lz=heave, az=0.0)
        time.sleep(0.1)

    print(">>> MISSION: T+28s to T+33s - Ascending towards Surface (Depth 1.5m)...")
    for _ in range(50):
        if not commander.running:
            return
        err = commander.current_depth - 1.5
        heave = float(np.clip(err * 0.8, -1.0, 1.0))
        commander.send_cmd(lx=0.1, ly=0.0, lz=heave, az=0.0)
        time.sleep(0.1)

    print(">>> MISSION: T+33s to T+35s - Mission Complete, Thrusters Idle...")
    for _ in range(20):
        commander.send_cmd(0.0, 0.0, 0.0, 0.0)
        time.sleep(0.1)


def main():
    print("=" * 60)
    print("   AUV HIGH-CLARITY SIMULATION VIDEO RECORDER")
    print("=" * 60)

    # 1. Clean up old processes
    print("[1/5] Cleaning up any previous simulator instances...")
    subprocess.run("pkill -9 -f 'ros_gz|open_frame_auv|thrust_allocator|depth_sensor|auv_gcs_panel|gz sim' 2>/dev/null || true",
                   shell=True)
    time.sleep(1.5)

    # 2. Launch Gazebo and GCS Panel
    print("[2/5] Starting Gazebo Ocean World and GCS Telemetry Cockpit...")
    os.environ['DISPLAY'] = ':0'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && "
        "source /home/sailakshmi/auv_ws/install/setup.bash && "
        "ros2 launch open_frame_auv_description sim.launch.py gcs:=true"
    )
    sim_proc = subprocess.Popen(["bash", "-c", launch_cmd], preexec_fn=os.setsid)

    # Wait for Gazebo and GUI to load
    print("Waiting 8 seconds for 3D ocean world and GCS cockpit to render...")
    time.sleep(8.0)

    # Focus and follow robot in Gazebo
    try:
        subprocess.run([
            "gz", "service", "-s", "/gui/move_to",
            "--reqtype", "gz.msgs.StringMsg",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "1500",
            "--req", 'data: "open_frame_auv"'
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run([
            "gz", "service", "-s", "/gui/follow",
            "--reqtype", "gz.msgs.StringMsg",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "1500",
            "--req", 'data: "open_frame_auv"'
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass

    # 3. Setup ROS 2 Mission Commander
    print("[3/5] Initializing ROS 2 telemetry & mission commander...")
    rclpy.init()
    commander = SimulationMissionCommander()
    ros_thread = threading.Thread(target=rclpy.spin, args=(commander,), daemon=True)
    ros_thread.start()

    # 4. Prepare Video Writers
    out_dir = "/home/sailakshmi/auv_ws"
    screen_video_path = os.path.join(out_dir, "simulation_recording_1080p.mp4")
    camera_video_path = os.path.join(out_dir, "simulation_onboard_camera.mp4")

    # Screen Capture (1920x1080)
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    screen_writer = cv2.VideoWriter(screen_video_path, fourcc, 20.0, (1920, 1080))
    cam_writer = cv2.VideoWriter(camera_video_path, fourcc, 20.0, (640, 480))

    print(f"[4/5] Recording started:")
    print(f"      - Desktop 1080p: {screen_video_path}")
    print(f"      - Onboard Cam:   {camera_video_path}")

    # Launch Mission Thread
    mission_thread = threading.Thread(target=run_mission_sequence, args=(commander,), daemon=True)
    mission_thread.start()

    # 5. Capture Loop (35 seconds @ 20 FPS = 700 frames)
    start_time = time.time()
    target_duration = 35.0  # seconds
    fps = 20.0
    frame_interval = 1.0 / fps

    with mss.mss() as sct:
        monitor = sct.monitors[1]  # primary 1920x1080 monitor
        frame_count = 0
        while (time.time() - start_time) < target_duration:
            t0 = time.time()

            # Grab screen frame
            sct_img = sct.grab(monitor)
            frame_bgra = np.array(sct_img)
            frame_bgr = cv2.cvtColor(frame_bgra, cv2.COLOR_BGRA2BGR)
            screen_writer.write(frame_bgr)

            # Grab onboard camera frame
            if commander.latest_image is not None:
                # Add CV HUD overlay if available
                cam_frame = commander.latest_image.copy()
                h, w = cam_frame.shape[:2]
                hud_text = f"DEPTH: {commander.current_depth:.2f}m | T+{time.time()-start_time:.1f}s"
                cv2.putText(cam_frame, hud_text, (20, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 200), 2)
                cam_writer.write(cam_frame)

            frame_count += 1
            if frame_count % 50 == 0:
                elapsed = time.time() - start_time
                print(f"   [Recording] {elapsed:.1f}s / {target_duration}s ({frame_count} frames captured)...")

            # Maintain 20 FPS timing
            dt = time.time() - t0
            sleep_time = frame_interval - dt
            if sleep_time > 0:
                time.sleep(sleep_time)

    commander.running = False
    mission_thread.join(timeout=1.0)

    # Finalize recordings
    print("[5/5] Finalizing video files...")
    screen_writer.release()
    cam_writer.release()

    commander.send_cmd(0.0, 0.0, 0.0, 0.0)
    commander.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    # Terminate simulation
    try:
        os.killpg(os.getpgid(sim_proc.pid), signal.SIGTERM)
        sim_proc.wait(timeout=3.0)
    except Exception:
        subprocess.run("pkill -9 -f 'ros_gz|open_frame_auv|thrust_allocator|depth_sensor|auv_gcs_panel|gz sim' 2>/dev/null || true",
                       shell=True)

    # Verification
    print("=" * 60)
    print("RECORDING COMPLETED SUCCESSFULLY!")
    for vpath in [screen_video_path, camera_video_path]:
        if os.path.exists(vpath):
            size_mb = os.path.getsize(vpath) / (1024 * 1024)
            cap = cv2.VideoCapture(vpath)
            total_f = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
            width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            cap.release()
            print(f"File: {os.path.basename(vpath)}")
            print(f"  Path: {vpath}")
            print(f"  Resolution: {width}x{height}")
            print(f"  Total Frames: {total_f} ({total_f / 20.0:.1f} seconds)")
            print(f"  Size: {size_mb:.2f} MB")
        else:
            print(f"Error: {vpath} not found!")
    print("=" * 60)


if __name__ == '__main__':
    main()
