#!/usr/bin/env python3
"""
GNSS covariance and heading noise for the simulated Hunter.

ros_gz_bridge publishes Gazebo's NavSat as sensor_msgs/NavSatFix with
COVARIANCE_TYPE_UNKNOWN and an all-zero covariance, and the body IMU standing
in for the dual-antenna heading has a noise-free orientation with a zero
covariance. robot_localization floors a zero variance at 1e-9, so the map EKF
took both as exact (a pose sigma of about 2 mm) and followed every GNSS
sample. The real receiver reports both. This node republishes

  gps_base/fix_gz -> gps_base/fix  position_covariance diag(h, h, v)^2,
                                   COVARIANCE_TYPE_DIAGONAL_KNOWN
  gps_base/yaw_gz -> gps_base/yaw  heading with N(0, yaw_sigma) noise and
                                   orientation_covariance
                                   diag(roll_pitch_sigma, roll_pitch_sigma,
                                   yaw_sigma)^2

The Gazebo NavSat sensor adds the position noise itself (gps.urdf.xacro: about
1 cm horizontal, 2 cm vertical), so the fix keeps its values and gets the
matching covariance. Stamps, frames and the IMU rates pass through unchanged.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, NavSatFix


class GnssSimCovariance(Node):

    def __init__(self):
        super().__init__('gnss_sim_covariance')
        horizontal = self.declare_parameter('horizontal_sigma', 0.01).value
        vertical = self.declare_parameter('vertical_sigma', 0.02).value
        self.yaw_sigma = self.declare_parameter('yaw_sigma', math.radians(0.2)).value
        roll_pitch = self.declare_parameter('roll_pitch_sigma', math.radians(0.5)).value
        seed = self.declare_parameter('seed', -1).value
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        self.position_covariance = [horizontal ** 2, 0.0, 0.0,
                                    0.0, horizontal ** 2, 0.0,
                                    0.0, 0.0, vertical ** 2]
        self.orientation_covariance = [roll_pitch ** 2, 0.0, 0.0,
                                       0.0, roll_pitch ** 2, 0.0,
                                       0.0, 0.0, self.yaw_sigma ** 2]

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.fix_pub = self.create_publisher(NavSatFix, 'gps_base/fix', qos)
        self.yaw_pub = self.create_publisher(Imu, 'gps_base/yaw', qos)
        self.create_subscription(NavSatFix, 'gps_base/fix_gz', self.on_fix, qos)
        self.create_subscription(Imu, 'gps_base/yaw_gz', self.on_yaw, qos)
        self.get_logger().info(
            f'GNSS sigma {horizontal:.3f} m horizontal, {vertical:.3f} m vertical; '
            f'heading noise and sigma {math.degrees(self.yaw_sigma):.2f} deg')

    def on_fix(self, msg):
        msg.position_covariance = self.position_covariance
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_pub.publish(msg)

    def on_yaw(self, msg):
        if self.yaw_sigma > 0.0:
            # Heading error: a rotation about the world z axis (the orientation
            # is world referenced), applied on the left: q <- Rz(e) * q.
            half = 0.5 * self.rng.normal(0.0, self.yaw_sigma)
            s, c = math.sin(half), math.cos(half)
            q = msg.orientation
            w, x, y, z = q.w, q.x, q.y, q.z
            q.w = c * w - s * z
            q.x = c * x - s * y
            q.y = c * y + s * x
            q.z = c * z + s * w
        msg.orientation_covariance = self.orientation_covariance
        self.yaw_pub.publish(msg)


def main():
    rclpy.init()
    node = GnssSimCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
