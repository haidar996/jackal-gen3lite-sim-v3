#!/usr/bin/env python3
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from jackal_gen3lite_teleop import scan_core
from jackal_gen3lite_teleop import whole_body_core as core
from jackal_gen3lite_teleop.local_map import LocalMap

BANDS = [
    (0.0, 0.5, (1.0, 0.55, 0.1)),
    (0.5, 1.0, (0.2, 0.85, 0.35)),
    (1.0, 1.5, (0.2, 0.55, 1.0)),
    (1.5, 10.0, (0.75, 0.35, 1.0)),
]


class LocalMapNode(Node):
    def __init__(self):
        super().__init__('local_map')
        self.declare_parameter('namespace', '/j100_0001')
        self.declare_parameter('robot_description_topic', 'robot_description')
        self.declare_parameter('odom_topic', 'ground_truth/odom')
        self.declare_parameter('joint_states_topic', 'platform/joint_states')
        self.declare_parameter('depth_topic', 'sensors/camera_0/depth/image')
        self.declare_parameter('depth_info_topic', 'sensors/camera_0/depth/camera_info')
        self.declare_parameter('color_topic', 'sensors/camera_0/color/image')
        self.declare_parameter('resolution', 0.07)
        self.declare_parameter('size_x', 12.0)
        self.declare_parameter('size_y', 8.0)
        self.declare_parameter('z_min', 0.05)
        self.declare_parameter('z_max', 2.5)
        self.declare_parameter('min_range', 0.3)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('robot_padding', 0.05)
        self.declare_parameter('floor_height', 0.0)
        self.declare_parameter('floor_margin', 0.05)
        self.declare_parameter('pixel_stride', 2)
        self.declare_parameter('map_rate', 5.0)
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('input_timeout', 1.0)
        self.declare_parameter('use_color', True)
        self.declare_parameter('save_path', os.path.join(
            os.path.expanduser('~'), 'jackal_gen3lite_sim_v3', 'data', 'local_map.npz'))

        ns = self.get_parameter('namespace').value.strip('/')
        self.ns = '/' + ns
        self.input_timeout = float(self.get_parameter('input_timeout').value)
        self.map_rate = float(self.get_parameter('map_rate').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.use_color = bool(self.get_parameter('use_color').value)
        self.save_path = os.path.expanduser(str(self.get_parameter('save_path').value))
        self.map = LocalMap(
            self.get_parameter('resolution').value,
            self.get_parameter('size_x').value,
            self.get_parameter('size_y').value,
            self.get_parameter('z_min').value,
            self.get_parameter('z_max').value,
            self.get_parameter('min_range').value,
            self.get_parameter('max_range').value,
            self.get_parameter('robot_padding').value,
            self.get_parameter('floor_height').value,
            self.get_parameter('floor_margin').value,
            self.get_parameter('pixel_stride').value,
        )

        self.robot = None
        self.base = None
        self.base_time = 0.0
        self.joints = None
        self.joints_time = 0.0
        self.depth = None
        self.depth_time = 0.0
        self.depth_new = False
        self.depth_info = None
        self.color = None
        self.color_time = 0.0
        self.frames = 0
        self.last_integrate = 0.0
        self.last_status_time = 0.0
        self.integrate_count = 0

        self.occupancy_publisher = self.create_publisher(OccupancyGrid, '~/occupancy', 10)
        self.marker_publisher = self.create_publisher(MarkerArray, '~/markers', 10)
        self.cloud_publisher = self.create_publisher(PointCloud2, '~/cloud', 10)
        self.status_publisher = self.create_publisher(String, '~/status', 10)
        self.create_service(Trigger, '~/save', self.on_save)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, self.ns + '/' + self.get_parameter('robot_description_topic').value,
            self.on_description, latched)
        self.create_subscription(
            Odometry, self.ns + '/' + self.get_parameter('odom_topic').value,
            self.on_odom, 10)
        self.create_subscription(
            JointState, self.ns + '/' + self.get_parameter('joint_states_topic').value,
            self.on_joints, 10)
        self.create_subscription(
            Image, self.ns + '/' + self.get_parameter('depth_topic').value,
            self.on_depth, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, self.ns + '/' + self.get_parameter('depth_info_topic').value,
            self.on_depth_info, qos_profile_sensor_data)
        self.create_subscription(
            Image, self.ns + '/' + self.get_parameter('color_topic').value,
            self.on_color, qos_profile_sensor_data)

        self.create_timer(1.0 / max(self.map_rate, 1.0), self.on_map_timer)
        self.create_timer(1.0 / max(self.publish_rate, 0.1), self.on_publish_timer)
        self.get_logger().info('online local map ready (%d x %d x %d voxels)' % self.map.shape)

    def on_description(self, msg):
        try:
            self.robot = core.Robot(msg.data)
        except Exception as error:
            self.get_logger().error('failed to parse robot description: %s' % error)

    def on_odom(self, msg):
        quaternion = msg.pose.pose.orientation
        rotation = Rotation.from_quat(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        yaw = rotation.as_euler('xyz')[2]
        position = msg.pose.pose.position
        self.base = (position.x, position.y, yaw)
        self.base_time = time.monotonic()

    def on_joints(self, msg):
        positions = []
        for name in core.ARM_JOINTS:
            try:
                positions.append(msg.position[msg.name.index(name)])
            except ValueError:
                return
        self.joints = np.array(positions, dtype=float)
        self.joints_time = time.monotonic()

    def on_depth(self, msg):
        self.depth = msg
        self.depth_time = time.monotonic()
        self.depth_new = True

    def on_depth_info(self, msg):
        self.depth_info = msg

    def on_color(self, msg):
        self.color = msg
        self.color_time = time.monotonic()

    def depth_array(self, msg):
        if msg.encoding != '32FC1':
            return None
        data = np.frombuffer(msg.data, dtype=np.float32)
        rows = data.reshape(msg.height, msg.step // 4)
        return rows[:, :msg.width].copy()

    def rgb_array(self, msg):
        if msg is None:
            return None
        data = np.frombuffer(msg.data, dtype=np.uint8)
        rows = data.reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            return pixels.copy()
        if msg.encoding == 'bgr8':
            return pixels[:, :, ::-1].copy()
        return None

    def on_map_timer(self):
        now = time.monotonic()
        if not self.depth_new or self.depth is None or self.depth_info is None:
            return
        if (self.robot is None or self.base is None or self.joints is None or
                now - self.base_time > self.input_timeout or
                now - self.joints_time > self.input_timeout or
                now - self.depth_time > self.input_timeout):
            return
        depth_message = self.depth
        self.depth_new = False
        depth = self.depth_array(depth_message)
        if depth is None:
            return
        intrinsic = np.asarray(self.depth_info.k, dtype=float).reshape(3, 3)
        camera_pose = (core.base_matrix(self.base) @ self.robot.camera(self.joints)
                       @ scan_core.optical_offset())
        rgb = self.rgb_array(self.color) if self.use_color else None
        started = time.monotonic()
        points = self.map.integrate(
            depth, intrinsic, camera_pose, rgb,
            self.robot, self.base, self.joints)
        self.last_integrate = time.monotonic() - started
        self.integrate_count += 1
        self.frames = points

    def occupied_points(self):
        indices = np.argwhere(self.map.occupied)
        if not len(indices):
            return np.zeros((0, 3), dtype=np.float32)
        return (self.map.origin + (indices + 0.5) * self.map.resolution).astype(np.float32)

    def build_cloud(self, points, stamp):
        message = PointCloud2()
        message.header.frame_id = 'odom'
        message.header.stamp = stamp
        message.height = 1
        message.width = int(len(points))
        message.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 12
        message.row_step = 12 * message.width
        message.data = np.ascontiguousarray(points, dtype=np.float32).tobytes()
        message.is_dense = True
        return message

    def build_markers(self, points, stamp):
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        if not len(points):
            return markers
        for index, (low, high, color) in enumerate(BANDS):
            keep = (points[:, 2] >= low) & (points[:, 2] < high)
            if not np.any(keep):
                continue
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = stamp
            marker.ns = 'local_map'
            marker.id = 10 + index
            marker.type = Marker.POINTS
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = self.map.resolution * 0.8
            marker.scale.y = self.map.resolution * 0.8
            marker.scale.z = self.map.resolution * 0.8
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
                color[0], color[1], color[2], 0.9)
            marker.points = [
                Point(x=float(point[0]), y=float(point[1]), z=float(point[2]))
                for point in points[keep]
            ]
            markers.markers.append(marker)
        return markers

    def on_publish_timer(self):
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        grid = self.map.occupancy_grid2d()
        message = OccupancyGrid()
        message.header.frame_id = 'odom'
        message.header.stamp = stamp
        message.info.resolution = float(grid['resolution'])
        message.info.width = int(grid['width'])
        message.info.height = int(grid['height'])
        message.info.origin.position.x = float(grid['origin'][0])
        message.info.origin.position.y = float(grid['origin'][1])
        message.info.origin.position.z = float(grid['origin'][2])
        message.info.origin.orientation.w = 1.0
        message.data = [int(value) for value in grid['data'].ravel()]
        self.occupancy_publisher.publish(message)
        points = self.occupied_points()
        self.marker_publisher.publish(self.build_markers(points, stamp))
        self.cloud_publisher.publish(self.build_cloud(points, stamp))
        if now - self.last_status_time >= 1.0:
            self.last_status_time = now
            text = 'voxels %d  frames %d  integrate %.3f s  last points %d' % (
                int(np.count_nonzero(self.map.occupied)), self.integrate_count,
                self.last_integrate, self.frames)
            self.status_publisher.publish(String(data=text))

    def on_save(self, request, response):
        directory = os.path.dirname(self.save_path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        try:
            self.map.save(self.save_path)
            response.success = True
            response.message = self.save_path
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LocalMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
