#!/usr/bin/env python3
"""Simulated depth/pressure sensor from the Gazebo odometry (ground truth) of the vehicle.

Water surface is at world z = 0, so depth = -z. Publishes:
  /auv/depth     std_msgs/Float64          metres
  /auv/pressure  sensor_msgs/FluidPressure Pa (absolute: atmosphere + rho*g*depth)
Gaussian noise (std dev in metres) is added to the depth before computing pressure.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Float64


class DepthSensor(Node):
    def __init__(self):
        super().__init__('depth_sensor')
        self.declare_parameter('odom_topic', '/model/open_frame_auv/odometry')
        self.declare_parameter('noise_std', 0.01)
        self.declare_parameter('water_density', 1025.0)
        self.declare_parameter('sensor_z_offset', 0.0)   # sensor height above base_link origin (m)
        self.pub_d = self.create_publisher(Float64, '/auv/depth', 10)
        self.pub_p = self.create_publisher(FluidPressure, '/auv/pressure', 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)

    def on_odom(self, msg):
        z = msg.pose.pose.position.z + self.get_parameter('sensor_z_offset').value
        depth = -z + float(np.random.normal(0.0, self.get_parameter('noise_std').value))
        self.pub_d.publish(Float64(data=depth))
        p = FluidPressure()
        p.header.stamp = msg.header.stamp
        p.header.frame_id = 'base_link'
        p.fluid_pressure = 101325.0 + self.get_parameter('water_density').value * 9.80665 * max(depth, 0.0)
        p.variance = 0.0
        self.pub_p.publish(p)


def main():
    rclpy.init()
    node = DepthSensor()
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
