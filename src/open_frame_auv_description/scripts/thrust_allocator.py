#!/usr/bin/env python3
"""Thrust allocator: geometry_msgs/Twist on /cmd_vel -> 6 thruster force commands (N).

Teleop (e.g. teleop_twist_keyboard) publishes /cmd_vel. Each Twist component in [-1, 1] is scaled to a body
force or torque, allocated over the six thrusters with a pseudo-inverse, and published as std_msgs/Float64
on /model/open_frame_auv/joint/<thruster>_joint/cmd_thrust (bridged to Gazebo).

Controllable axes with this thruster layout: surge (linear.x), sway (linear.y), heave (linear.z),
roll (angular.x) and yaw (angular.z). Pitch has no actuator, so angular.y is ignored.
"""
import numpy as np

NAMES = ['thruster_h_fwdport', 'thruster_h_fwdstbd', 'thruster_h_aftport', 'thruster_h_aftstbd',
         'thruster_v_port', 'thruster_v_stbd']
S = np.sqrt(0.5)
# thruster positions and thrust axes in base_link (must match the URDF)
POS = np.array([[0.235, 0.15, -0.05], [0.235, -0.15, -0.05], [-0.235, 0.15, -0.05], [-0.235, -0.15, -0.05],
                [0.0, 0.15, 0.0], [0.0, -0.15, 0.0]])
AXES = np.array([[S, -S, 0], [S, S, 0], [-S, -S, 0], [-S, S, 0], [0, 0, 1], [0, 0, 1]], dtype=float)
COM = np.array([0.0031, 0.0, 0.0294])


def build_B(com=COM):
    """5 x 6 matrix mapping thruster forces to [Fx, Fy, Fz, Tx(roll), Tz(yaw)] about the centre of mass."""
    cols = []
    for p, a in zip(POS, AXES):
        tau = np.cross(p - com, a)
        cols.append([a[0], a[1], a[2], tau[0], tau[2]])
    return np.array(cols).T


def allocate(wrench, pinv, lo=-30.0, hi=35.0):
    """Minimum-norm thrust for the wrench, scaled down uniformly (direction kept) if any thruster saturates."""
    u = pinv @ wrench
    scale = 1.0
    for ui in u:
        if ui > hi:
            scale = min(scale, hi / ui)
        elif ui < lo:
            scale = min(scale, lo / ui)
    return u * scale


try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64
except ImportError:  # allows importing build_B / allocate for tests without ROS
    rclpy = None


class ThrustAllocator(Node if rclpy else object):
    def __init__(self):
        super().__init__('thrust_allocator')
        self.declare_parameter('max_force', [40.0, 40.0, 40.0])     # N at command = 1 (surge, sway, heave)
        self.declare_parameter('max_roll_torque', 5.0)               # Nm
        self.declare_parameter('max_yaw_torque', 5.0)                # Nm
        self.declare_parameter('min_thrust', -30.0)
        self.declare_parameter('max_thrust', 35.0)
        self.declare_parameter('cmd_timeout', 0.5)                   # s without /cmd_vel -> zero thrust
        self.declare_parameter('namespace', 'open_frame_auv')
        self.pinv = np.linalg.pinv(build_B())
        self.wrench = np.zeros(5)
        self.last_cmd = self.get_clock().now()
        ns = self.get_parameter('namespace').value
        self.pubs = [self.create_publisher(Float64, '/model/%s/joint/%s_joint/cmd_thrust' % (ns, n), 10) for n in NAMES]
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(0.05, self.on_timer)
        self.get_logger().info('thrust_allocator ready: listening on /cmd_vel')

    def on_cmd(self, msg):
        f = self.get_parameter('max_force').value
        c = lambda v: float(np.clip(v, -1.0, 1.0))
        self.wrench = np.array([c(msg.linear.x) * f[0], c(msg.linear.y) * f[1], c(msg.linear.z) * f[2],
                                c(msg.angular.x) * self.get_parameter('max_roll_torque').value,
                                c(msg.angular.z) * self.get_parameter('max_yaw_torque').value])
        self.last_cmd = self.get_clock().now()

    def on_timer(self):
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        w = self.wrench if age < self.get_parameter('cmd_timeout').value else np.zeros(5)
        u = allocate(w, self.pinv, self.get_parameter('min_thrust').value, self.get_parameter('max_thrust').value)
        for pub, ui in zip(self.pubs, u):
            pub.publish(Float64(data=float(ui)))


def main():
    rclpy.init()
    node = ThrustAllocator()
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
