#!/usr/bin/env python3
"""
Point clouds for the simulated OAK-D W cameras, made from their depth images.

Gazebo Sim (Harmonic, gz-sensors 8) also computes a cloud for an RGB-D
camera, but writes it in the camera's x-forward frame while labelling it with
the image's optical frame, so the bridge does not carry it. This node does
what depthai-ros's depth_image_proc pipeline does on the robot: it
back-projects <camera>/stereo/image_raw (32FC1 metres, or 16UC1 millimetres)
through <camera>/stereo/camera_info into <camera>/points, in the depth
image's optical frame, coloured from <camera>/rgb/image_raw (the same Gazebo
sensor, so the stamps match exactly).

Lazy: it subscribes to a camera's images only while that camera's cloud has
subscribers, so Gazebo renders the camera only while someone uses it.
"""

from message_filters import Subscriber, TimeSynchronizer
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

XYZ = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
       for i, n in enumerate(('x', 'y', 'z'))]
XYZRGB = XYZ + [PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1)]


class Camera:
    """One camera's cloud publisher and its on-demand image subscriptions."""

    def __init__(self, node, name, color):
        self.node, self.name, self.color = node, name, color
        self.pub = node.create_publisher(PointCloud2, f'{name}/points', 2)
        self.subs = None
        self.sync = None
        self.rays = None
        self.rays_key = None
        self.warned = False

    def update(self):
        wanted = self.pub.get_subscription_count() > 0
        if wanted and self.subs is None:
            self.subs = [
                Subscriber(self.node, Image, f'{self.name}/stereo/image_raw'),
                Subscriber(self.node, CameraInfo, f'{self.name}/stereo/camera_info'),
            ]
            if self.color:
                self.subs.append(Subscriber(self.node, Image, f'{self.name}/rgb/image_raw'))
            self.sync = TimeSynchronizer(self.subs, 5)
            self.sync.registerCallback(self.on_images)
        elif not wanted and self.subs is not None:
            for sub in self.subs:
                self.node.destroy_subscription(sub.sub)
            self.subs = None
            self.sync = None

    def depth_metres(self, depth):
        if depth.encoding == '32FC1':
            return np.frombuffer(depth.data, np.float32).reshape(
                depth.height, depth.step // 4)[:, :depth.width]
        if depth.encoding == '16UC1':
            return np.frombuffer(depth.data, np.uint16).reshape(
                depth.height, depth.step // 2)[:, :depth.width].astype(np.float32) / 1000.0
        if not self.warned:
            self.node.get_logger().warning(
                f'{self.name}: depth encoding {depth.encoding} not supported')
            self.warned = True
        return None

    def on_images(self, depth, info, rgb=None):
        z = self.depth_metres(depth)
        if z is None:
            return
        h, w = z.shape
        key = (h, w, info.k[0], info.k[4], info.k[2], info.k[5])
        if key != self.rays_key:
            u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
            self.rays = ((u - key[4]) / key[2], (v - key[5]) / key[3])
            self.rays_key = key
        valid = np.isfinite(z) & (z > 0.0)
        zv = z[valid]
        colour = (rgb is not None and rgb.encoding == 'rgb8'
                  and rgb.height == h and rgb.width == w)
        points = np.empty((zv.size, 4 if colour else 3), np.float32)
        points[:, 0] = self.rays[0][valid] * zv
        points[:, 1] = self.rays[1][valid] * zv
        points[:, 2] = zv
        if colour:
            c = np.frombuffer(rgb.data, np.uint8).reshape(h, rgb.step)[:, :3 * w]
            c = c.reshape(h, w, 3)[valid].astype(np.uint32)
            points[:, 3] = ((c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]).view(np.float32)

        cloud = PointCloud2()
        cloud.header = depth.header
        cloud.height = 1
        cloud.width = zv.size
        cloud.fields = XYZRGB if colour else XYZ
        cloud.is_bigendian = False
        cloud.point_step = points.shape[1] * 4
        cloud.row_step = cloud.point_step * zv.size
        cloud.is_dense = True
        cloud.data = points.tobytes()
        self.pub.publish(cloud)


class DepthToPoints(Node):

    def __init__(self):
        super().__init__('oakd_depth_to_points')
        cameras = self.declare_parameter('cameras', ['front_camera', 'back_camera']).value
        color = self.declare_parameter('color', True).value
        self.cameras = [Camera(self, name, color) for name in cameras]
        # Steady clock: keep checking for subscribers while the simulation is paused.
        self.create_timer(0.5, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def update(self):
        for camera in self.cameras:
            camera.update()


def main():
    rclpy.init()
    node = DepthToPoints()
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
