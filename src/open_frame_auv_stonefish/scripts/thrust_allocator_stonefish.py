#!/usr/bin/env python3
"""Stonefish Thrust Allocator: /cmd_vel (Twist) -> /auv/thruster_setpoints (Float64MultiArray)

Translates body velocity/force commands from teleop or autonomy into normalized thruster setpoints [-1, 1]
for the 6 Stonefish thrusters:
  0: thruster_h_fwdport
  1: thruster_h_fwdstbd
  2: thruster_h_aftport
  3: thruster_h_aftstbd
  4: thruster_v_port
  5: thruster_v_stbd
"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray

S = np.sqrt(0.5)  # 45 deg vectored horizontal thrusters
# Thruster positions and unit thrust vectors in base_link
POS = np.array([
    [0.235, 0.15, -0.05],
    [0.235, -0.15, -0.05],
    [-0.235, 0.15, -0.05],
    [-0.235, -0.15, -0.05],
    [0.0, 0.15, 0.0],
    [0.0, -0.15, 0.0]
])
AXES = np.array([
    [S, -S, 0.0],
    [S, S, 0.0],
    [-S, -S, 0.0],
    [-S, S, 0.0],
    [0.0, 0.0, 1.0],
    [0.0, 0.0, 1.0]
], dtype=float)
COM = np.array([0.0031, 0.0, 0.0294])


def build_B(com=COM):
    cols = []
    for p, a in zip(POS, AXES):
        tau = np.cross(p - com, a)
        cols.append([a[0], a[1], a[2], tau[0], tau[2]])
    return np.array(cols).T


class StonefishThrustAllocator(Node):
    def __init__(self):
        super().__init__('thrust_allocator_stonefish')
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('max_setpoint', 1.0)
        self.pinv = np.linalg.pinv(build_B())

        self.wrench = np.zeros(5)
        self.last_cmd = self.get_clock().now()

        self.pub = self.create_publisher(Float64MultiArray, '/auv/thruster_setpoints', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.05, self.on_timer)  # 20 Hz
        self.get_logger().info('Stonefish thrust allocator ready: listening on /cmd_vel')

    def on_cmd(self, msg: Twist):
        c = lambda v: float(np.clip(v, -1.0, 1.0))
        # [Fx(surge), Fy(sway), Fz(heave), Tx(roll), Tz(yaw)]
        self.wrench = np.array([
            c(msg.linear.x),
            c(msg.linear.y),
            c(msg.linear.z),
            c(msg.angular.x) * 0.3,
            c(msg.angular.z) * 0.5
        ])
        self.last_cmd = self.get_clock().now()

    def on_timer(self):
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        w = self.wrench if age < self.get_parameter('cmd_timeout').value else np.zeros(5)
        u = self.pinv @ w

        # Scale uniformly if any thruster exceeds max_setpoint
        max_val = np.max(np.abs(u))
        max_sp = self.get_parameter('max_setpoint').value
        if max_val > max_sp:
            u = u * (max_sp / max_val)

        msg = Float64MultiArray()
        msg.data = [float(ui) for ui in u]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = StonefishThrustAllocator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
