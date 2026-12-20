#!/usr/bin/env python3
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from jackal_gen3lite_teleop import scan_core
from jackal_gen3lite_teleop import whole_body_core as core

PROFILE_COLORS = {
    'low': (1.0, 0.3, 0.2),
    'mid': (0.2, 0.9, 0.3),
    'high': (0.3, 0.5, 1.0),
}


class SceneScan(Node):
    def __init__(self):
        super().__init__('scene_scan')
        self.declare_parameter('namespace', '/j100_0001')
        self.declare_parameter('output_dir', os.path.join(
            os.path.expanduser('~'), 'jackal_gen3lite_sim_v3', 'data', 'scan'))
        self.declare_parameter('odom_topic', 'ground_truth/odom')
        self.declare_parameter('joint_states_topic', 'platform/joint_states')
        self.declare_parameter('robot_description_topic', 'robot_description')
        self.declare_parameter('base_topic', 'cmd_vel')
        self.declare_parameter('color_topic', 'sensors/camera_0/color/image')
        self.declare_parameter('color_info_topic', 'sensors/camera_0/color/camera_info')
        self.declare_parameter('depth_topic', 'sensors/camera_0/depth/image')
        self.declare_parameter('depth_info_topic', 'sensors/camera_0/depth/camera_info')
        self.declare_parameter('arm_action', 'arm_0_joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('yaw_count', scan_core.DEFAULT_YAW_COUNT)
        self.declare_parameter('camera_x', scan_core.DEFAULT_CAMERA_X)
        self.declare_parameter('base_speed', 0.3)
        self.declare_parameter('base_accel', 4.0)
        self.declare_parameter('base_gain', 2.0)
        self.declare_parameter('base_yaw_tolerance', 0.015)
        self.declare_parameter('base_settle', 0.4)
        self.declare_parameter('base_timeout', 40.0)
        self.declare_parameter('base_drift_limit', 0.05)
        self.declare_parameter('arm_duration', 2.5)
        self.declare_parameter('arm_settle', 0.4)
        self.declare_parameter('arm_settle_timeout', 6.0)
        self.declare_parameter('arm_joint_tolerance', 0.03)
        self.declare_parameter('capture_timeout', 2.0)
        self.declare_parameter('pair_tolerance', 0.25)
        self.declare_parameter('input_timeout', 10.0)
        self.declare_parameter('min_depth', 0.3)
        self.declare_parameter('max_depth', 8.0)
        self.declare_parameter('voxel_size', 0.05)
        self.declare_parameter('overlap_radius', 0.12)
        self.declare_parameter('save_cloud', True)

        ns = self.get_parameter('namespace').value.strip('/')
        self.ns = '/' + ns
        self.output_dir = os.path.expanduser(str(self.get_parameter('output_dir').value))
        self.yaw_count = int(self.get_parameter('yaw_count').value)
        self.camera_x = float(self.get_parameter('camera_x').value)
        self.max_base_speed = float(self.get_parameter('base_speed').value)
        self.max_base_accel = float(self.get_parameter('base_accel').value)
        self.base_gain = float(self.get_parameter('base_gain').value)
        self.base_tolerance = float(self.get_parameter('base_yaw_tolerance').value)
        self.base_settle = float(self.get_parameter('base_settle').value)
        self.base_timeout = float(self.get_parameter('base_timeout').value)
        self.base_drift_limit = float(self.get_parameter('base_drift_limit').value)
        self.arm_duration = float(self.get_parameter('arm_duration').value)
        self.arm_settle = float(self.get_parameter('arm_settle').value)
        self.arm_settle_timeout = float(self.get_parameter('arm_settle_timeout').value)
        self.arm_joint_tolerance = float(self.get_parameter('arm_joint_tolerance').value)
        self.capture_timeout = float(self.get_parameter('capture_timeout').value)
        self.pair_tolerance = float(self.get_parameter('pair_tolerance').value)
        self.input_timeout = float(self.get_parameter('input_timeout').value)
        self.min_depth = float(self.get_parameter('min_depth').value)
        self.max_depth = float(self.get_parameter('max_depth').value)
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.overlap_radius = float(self.get_parameter('overlap_radius').value)
        self.save_cloud = bool(self.get_parameter('save_cloud').value)

        self.lock = threading.Lock()
        self.robot = None
        self.world = core.World()
        self.base = None
        self.base_time = 0.0
        self.joints = None
        self.joints_time = 0.0
        self.color = None
        self.color_stamp = 0.0
        self.color_time = 0.0
        self.depth = None
        self.depth_stamp = 0.0
        self.depth_time = 0.0
        self.depth_info = None

        self.base_publisher = self.create_publisher(
            TwistStamped, self.ns + '/' + self.get_parameter('base_topic').value, 10)
        self.status_publisher = self.create_publisher(String, '~/status', 10)
        self.marker_publisher = self.create_publisher(MarkerArray, '~/markers', 10)

        self.create_service(Trigger, '~/start', self.on_start)
        self.create_service(Trigger, '~/stop', self.on_stop)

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
            Image, self.ns + '/' + self.get_parameter('color_topic').value,
            self.on_color, qos_profile_sensor_data)
        self.create_subscription(
            Image, self.ns + '/' + self.get_parameter('depth_topic').value,
            self.on_depth, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, self.ns + '/' + self.get_parameter('depth_info_topic').value,
            self.on_depth_info, qos_profile_sensor_data)

        self.arm_client = ActionClient(
            self, FollowJointTrajectory,
            self.ns + '/' + self.get_parameter('arm_action').value)

        self.base_target_yaw = None
        self.base_active = False
        self.last_angular = 0.0
        self.last_base_tick = None
        self.base_running = False
        self.base_odom = None
        self.base_odom_time = 0.0

        self.stop_event = threading.Event()
        self.worker = None
        self.status_text = 'idle'

        self.create_timer(0.05, self.on_base_timer)

    def on_description(self, msg):
        try:
            robot = core.Robot(msg.data)
            with self.lock:
                self.robot = robot
        except Exception as error:
            self.get_logger().error('failed to parse robot description: %s' % error)

    def on_odom(self, msg):
        quaternion = msg.pose.pose.orientation
        rotation = Rotation.from_quat(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        yaw = rotation.as_euler('xyz')[2]
        position = msg.pose.pose.position
        with self.lock:
            self.base = (position.x, position.y, yaw)
            self.base_time = time.monotonic()

    def on_joints(self, msg):
        positions = []
        for name in core.ARM_JOINTS:
            try:
                positions.append(msg.position[msg.name.index(name)])
            except ValueError:
                return
        with self.lock:
            self.joints = np.array(positions, dtype=float)
            self.joints_time = time.monotonic()

    def on_color(self, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        with self.lock:
            self.color = msg
            self.color_stamp = stamp
            self.color_time = time.monotonic()

    def on_depth(self, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        with self.lock:
            self.depth = msg
            self.depth_stamp = stamp
            self.depth_time = time.monotonic()

    def on_depth_info(self, msg):
        with self.lock:
            self.depth_info = msg

    def publish_base(self, angular):
        stamp = self.get_clock().now().to_msg()
        msg = TwistStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = float(angular)
        self.base_publisher.publish(msg)

    def publish_base_zero(self, count=5):
        for _ in range(count):
            self.publish_base(0.0)
            time.sleep(0.02)

    def on_base_timer(self):
        if not self.base_active:
            return
        now = time.monotonic()
        with self.lock:
            base = self.base
            target = self.base_target_yaw
        desired = 0.0
        if base is not None and target is not None:
            error = core.wrap(target - base[2])
            if abs(error) >= self.base_tolerance:
                desired = float(np.clip(self.base_gain * error,
                                        -self.max_base_speed, self.max_base_speed))
        dt = 0.05 if self.last_base_tick is None else min(max(now - self.last_base_tick, 0.0), 0.2)
        self.last_base_tick = now
        step = self.max_base_accel * dt
        angular = self.last_angular + max(-step, min(step, desired - self.last_angular))
        if abs(angular) < 0.005 and desired == 0.0:
            angular = 0.0
        self.last_angular = angular
        self.publish_base(angular)

    def wait_future(self, future, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not self.stop_event.is_set():
            if future.done():
                return True
            if time.monotonic() > deadline:
                return False
            time.sleep(0.02)
        return False

    def wait_inputs(self, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                ready = (self.robot is not None and self.base is not None and
                         self.joints is not None and self.depth_info is not None and
                         now - self.base_time <= 1.0 and now - self.joints_time <= 1.0)
            if ready:
                return True
            if now > deadline:
                return False
            time.sleep(0.05)
        return False

    def wait_base(self, target_yaw, timeout=20.0):
        deadline = time.monotonic() + timeout
        settled_at = None
        while rclpy.ok() and not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                base = self.base
            if base is not None:
                error = abs(core.wrap(target_yaw - base[2]))
                if error <= self.base_tolerance and abs(self.last_angular) < 0.02:
                    if settled_at is None:
                        settled_at = now
                    elif now - settled_at >= self.base_settle:
                        return True
                else:
                    settled_at = None
            if now > deadline:
                return False
            time.sleep(0.02)
        return False

    def rotation_path_clear(self, start_yaw, target_yaw, joints):
        with self.lock:
            base = self.base
        if base is None or self.robot is None or joints is None:
            return False
        delta = core.wrap(target_yaw - start_yaw)
        for alpha in np.linspace(0.0, 1.0, 9):
            yaw = core.wrap(start_yaw + delta * alpha)
            if self.world.base_clearance((base[0], base[1], yaw))[0] < 0.08:
                return False
            check = core.clearances(
                self.robot, self.world, (base[0], base[1], yaw), joints)
            if (check['obstacle'] < 0.05 or check['floor'] < 0.03 or
                    check['body'] < 0.02):
                return False
        return True

    def arm_path_clear(self, start, target):
        with self.lock:
            base = self.base
        if base is None or self.robot is None:
            return False
        for alpha in np.linspace(0.0, 1.0, 9):
            q = start + (target - start) * alpha
            check = core.clearances(self.robot, self.world, base, q)
            if (check['obstacle'] < 0.05 or check['floor'] < 0.03 or
                    check['body'] < 0.02):
                return False
        return True

    def wait_arm_settle(self, target):
        deadline = time.monotonic() + self.arm_settle_timeout
        reached_at = None
        while rclpy.ok() and not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                joints = self.joints
                joints_time = self.joints_time
            if (joints is not None and now - joints_time <= 0.5 and
                    float(np.max(np.abs(joints - np.asarray(target)))) <= self.arm_joint_tolerance):
                if reached_at is None:
                    reached_at = now
                elif now - reached_at >= self.arm_settle:
                    return True
            else:
                reached_at = None
            if now > deadline:
                return False
            time.sleep(0.02)
        return False

    def move_arm(self, target):
        if not self.arm_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('arm trajectory action not available')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(core.ARM_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in target]
        seconds = float(self.arm_duration)
        point.time_from_start = Duration(
            sec=int(seconds), nanosec=int((seconds - int(seconds)) * 1e9))
        goal.trajectory.points = [point]
        send_future = self.arm_client.send_goal_async(goal)
        if not self.wait_future(send_future, 3.0):
            return False
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return False
        result_future = handle.get_result_async()
        if not self.wait_future(result_future, self.arm_duration + 10.0):
            return False
        return self.wait_arm_settle(target)

    def wait_pair(self, start_time, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not self.stop_event.is_set():
            with self.lock:
                color = self.color
                depth = self.depth
                color_stamp = self.color_stamp
                depth_stamp = self.depth_stamp
                color_time = self.color_time
                depth_time = self.depth_time
                info = self.depth_info
            fresh = (color is not None and depth is not None and info is not None and
                     color_time >= start_time and depth_time >= start_time)
            if fresh and abs(color_stamp - depth_stamp) <= self.pair_tolerance:
                return color, depth, info
            if time.monotonic() > deadline:
                return None
            time.sleep(0.01)
        return None

    def image_rgb(self, msg):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        rows = data.reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            return pixels.copy()
        if msg.encoding == 'bgr8':
            return cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
        raise RuntimeError('unsupported color encoding %s' % msg.encoding)

    def image_depth(self, msg):
        if msg.encoding != '32FC1':
            raise RuntimeError('unsupported depth encoding %s' % msg.encoding)
        data = np.frombuffer(msg.data, dtype=np.float32)
        rows = data.reshape(msg.height, msg.step // 4)
        return rows[:, :msg.width].copy()

    def capture_view(self, session, index, stop_index, yaw, profile_name, target_joints):
        start = time.monotonic()
        pair = self.wait_pair(start, self.capture_timeout)
        if pair is None:
            raise RuntimeError('no synchronized RGB-D pair within timeout')
        color_msg, depth_msg, info = pair
        rgb = self.image_rgb(color_msg)
        depth = self.image_depth(depth_msg)
        with self.lock:
            base = self.base
            joints = self.joints
            robot = self.robot
        if base is None or joints is None or robot is None:
            raise RuntimeError('robot state unavailable during capture')
        camera_pose = (core.base_matrix(base) @ robot.camera(joints)
                       @ scan_core.optical_offset())
        intrinsic = np.asarray(info.k, dtype=float).reshape(3, 3)
        points, rows, columns = scan_core.unproject(depth, intrinsic)
        if len(points):
            keep = (points[:, 2] >= self.min_depth) & (points[:, 2] <= self.max_depth)
            points = points[keep]
            rows = rows[keep]
            columns = columns[keep]
        colors = rgb[rows, columns] if len(points) else np.zeros((0, 3), dtype=np.uint8)
        world_points = scan_core.transform_points(points, camera_pose)
        index_keep = scan_core.voxel_downsample_indices(world_points, self.voxel_size)
        view_points = world_points[index_keep]
        view_colors = colors[index_keep]

        rgb_name = 'frame_%03d_rgb.png' % index
        depth_name = 'frame_%03d_depth.npy' % index
        cv2.imwrite(os.path.join(session, 'rgb', rgb_name),
                    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        np.save(os.path.join(session, 'depth', depth_name), depth.astype(np.float32))

        stamp = color_msg.header.stamp.sec + 1e-9 * color_msg.header.stamp.nanosec
        metadata = {
            'index': index,
            'stop': stop_index,
            'profile': profile_name,
            'yaw': float(yaw),
            'base': [float(value) for value in base],
            'joints': [float(value) for value in joints],
            'target_joints': [float(value) for value in target_joints],
            'camera_pose': camera_pose.tolist(),
            'intrinsics': intrinsic.reshape(-1).tolist(),
            'rgb': os.path.join('rgb', rgb_name),
            'depth': os.path.join('depth', depth_name),
            'stamp': float(stamp),
        }
        return metadata, view_points, view_colors

    def build_markers(self, records, records_points):
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        if records_points:
            all_points = np.concatenate(records_points, axis=0)
            keep = scan_core.voxel_downsample_indices(all_points, 0.15)
            cloud = Marker()
            cloud.header.frame_id = 'odom'
            cloud.ns = 'scan_cloud'
            cloud.id = 1
            cloud.type = Marker.POINTS
            cloud.action = Marker.ADD
            cloud.pose.orientation.w = 1.0
            cloud.scale.x = 0.03
            cloud.scale.y = 0.03
            cloud.scale.z = 0.03
            cloud.color.r, cloud.color.g, cloud.color.b, cloud.color.a = (0.2, 0.8, 1.0, 0.7)
            cloud.points = [
                Point(x=float(point[0]), y=float(point[1]), z=float(point[2]))
                for point in all_points[keep]
            ]
            markers.markers.append(cloud)
        for position, record in enumerate(records):
            pose = np.asarray(record['camera_pose'], dtype=float)
            rotation = pose[:3, :3] @ Rotation.from_euler('y', -np.pi / 2.0).as_matrix()
            quaternion = Rotation.from_matrix(rotation).as_quat()
            arrow = Marker()
            arrow.header.frame_id = 'odom'
            arrow.ns = 'scan_views'
            arrow.id = 100 + int(record['index'])
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = float(pose[0, 3])
            arrow.pose.position.y = float(pose[1, 3])
            arrow.pose.position.z = float(pose[2, 3])
            arrow.pose.orientation.x = float(quaternion[0])
            arrow.pose.orientation.y = float(quaternion[1])
            arrow.pose.orientation.z = float(quaternion[2])
            arrow.pose.orientation.w = float(quaternion[3])
            arrow.scale.x = 0.22
            arrow.scale.y = 0.025
            arrow.scale.z = 0.025
            color = PROFILE_COLORS.get(record['profile'], (0.8, 0.8, 0.8))
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (
                color[0], color[1], color[2], 0.9)
            markers.markers.append(arrow)
        return markers

    def overlap_report(self, records, records_points, views_per_stop):
        pairs = []
        count = len(records)
        for index in range(count):
            stop = index // views_per_stop
            profile = index % views_per_stop
            if profile + 1 < views_per_stop:
                other = index + 1
                a = scan_core.overlap_fraction(
                    records_points[index], records_points[other],
                    self.overlap_radius, self.voxel_size)
                b = scan_core.overlap_fraction(
                    records_points[other], records_points[index],
                    self.overlap_radius, self.voxel_size)
                pairs.append({
                    'type': 'vertical',
                    'a': records[index]['index'],
                    'b': records[other]['index'],
                    'overlap': 0.5 * (a + b),
                })
            other_stop = (stop + 1) % (count // views_per_stop)
            other = other_stop * views_per_stop + profile
            a = scan_core.overlap_fraction(
                records_points[index], records_points[other],
                self.overlap_radius, self.voxel_size)
            b = scan_core.overlap_fraction(
                records_points[other], records_points[index],
                self.overlap_radius, self.voxel_size)
            pairs.append({
                'type': 'yaw',
                'a': records[index]['index'],
                'b': records[other]['index'],
                'overlap': 0.5 * (a + b),
            })
        report = {'pairs': pairs}
        for kind in ('yaw', 'vertical'):
            values = [pair['overlap'] for pair in pairs if pair['type'] == kind]
            if values:
                report[kind] = {
                    'mean': float(np.mean(values)),
                    'min': float(np.min(values)),
                    'max': float(np.max(values)),
                }
        return report

    def run_scan(self):
        self.stop_event.clear()
        session = None
        try:
            self.set_status('waiting for inputs')
            if not self.wait_inputs(self.input_timeout):
                raise RuntimeError('timed out waiting for robot state')
            with self.lock:
                base = self.base
                joints = self.joints
                robot = self.robot
            plan = scan_core.build_scan_plan(
                self.yaw_count, start_yaw=base[2], camera_x=self.camera_x)
            solved = scan_core.solve_arm_poses(robot, plan, seed=joints)
            if solved is None:
                raise RuntimeError('arm IK failed for a scan pose')
            for stop in solved:
                base_check = self.world.base_clearance(
                    (base[0], base[1], stop['yaw']))
                if base_check[0] < 0.08:
                    raise RuntimeError('base too close to %s at scan yaw' % base_check[1])
                for view in stop['views']:
                    check = core.clearances(
                        robot, self.world, (base[0], base[1], stop['yaw']), view['joints'])
                    if (check['obstacle'] < 0.05 or check['floor'] < 0.03 or
                            check['body'] < 0.02):
                        raise RuntimeError('scan pose clearance violation')
            session = os.path.join(self.output_dir, 'scan_' + time.strftime('%Y%m%d_%H%M%S'))
            os.makedirs(os.path.join(session, 'rgb'), exist_ok=True)
            os.makedirs(os.path.join(session, 'depth'), exist_ok=True)
            records = []
            records_points = []
            records_colors = []
            views_per_stop = len(solved[0]['views'])
            total = sum(len(stop['views']) for stop in solved)
            index = 0
            origin = (base[0], base[1])
            max_drift = 0.0
            self.last_angular = 0.0
            self.last_base_tick = None
            self.base_active = True
            for stop_index, stop in enumerate(solved):
                if self.stop_event.is_set():
                    raise RuntimeError('stopped')
                with self.lock:
                    current_base = self.base
                    current_joints = self.joints
                if current_base is not None and current_joints is not None:
                    if not self.rotation_path_clear(
                            current_base[2], stop['yaw'], current_joints):
                        raise RuntimeError('base rotation would collide with the scene')
                with self.lock:
                    self.base_target_yaw = stop['yaw']
                self.set_status('rotating to stop %d/%d' % (stop_index + 1, len(solved)))
                if not self.wait_base(stop['yaw'], self.base_timeout):
                    raise RuntimeError('base did not reach scan yaw')
                with self.lock:
                    base_now = self.base
                drift = math.hypot(base_now[0] - origin[0], base_now[1] - origin[1])
                max_drift = max(max_drift, drift)
                if drift > self.base_drift_limit:
                    raise RuntimeError('base drifted %.3f m from scan origin' % drift)
                for view in stop['views']:
                    if self.stop_event.is_set():
                        raise RuntimeError('stopped')
                    with self.lock:
                        current = self.joints
                    if current is None or not self.arm_path_clear(current, view['joints']):
                        raise RuntimeError('arm path would collide with the scene')
                    if not self.move_arm(view['joints']):
                        raise RuntimeError('arm move failed')
                    metadata, points, colors = self.capture_view(
                        session, index, stop_index, stop['yaw'], view['name'],
                        view['joints'])
                    drift = math.hypot(
                        metadata['base'][0] - origin[0], metadata['base'][1] - origin[1])
                    max_drift = max(max_drift, drift)
                    records.append(metadata)
                    records_points.append(points)
                    records_colors.append(colors)
                    self.set_status('view %d/%d (%s) base=%d/%d' % (
                        index + 1, total, view['name'], stop_index + 1, len(solved)))
                    with open(os.path.join(session, 'poses.json'), 'w') as handle:
                        json.dump(records, handle, indent=2)
                    index += 1
            report = self.overlap_report(records, records_points, views_per_stop)
            with open(os.path.join(session, 'report.json'), 'w') as handle:
                json.dump(report, handle, indent=2)
            if self.save_cloud and records_points:
                all_points = np.concatenate(records_points, axis=0)
                all_colors = np.concatenate(records_colors, axis=0)
                np.savez_compressed(
                    os.path.join(session, 'cloud.npz'),
                    points=all_points.astype(np.float32),
                    colors=all_colors.astype(np.uint8))
            manifest = {
                'session': session,
                'views': len(records),
                'yaw_stops': len(solved),
                'views_per_stop': views_per_stop,
                'yaw_count': self.yaw_count,
                'camera_x': self.camera_x,
                'voxel_size': self.voxel_size,
                'overlap_radius': self.overlap_radius,
                'max_base_drift': max_drift,
                'base_drift_limit': self.base_drift_limit,
                'overlap': {key: report[key] for key in ('yaw', 'vertical') if key in report},
            }
            with open(os.path.join(session, 'manifest.json'), 'w') as handle:
                json.dump(manifest, handle, indent=2)
            self.marker_publisher.publish(self.build_markers(records, records_points))
            self.set_status('scan complete: %d views -> %s' % (len(records), session))
        except Exception as error:
            if self.stop_event.is_set() or str(error) == 'stopped':
                self.set_status('scan stopped')
            else:
                self.set_status('scan failed: %s' % error)
        finally:
            self.base_target_yaw = None
            self.base_active = False
            self.last_angular = 0.0
            self.publish_base_zero()

    def set_status(self, text):
        self.status_text = text
        self.status_publisher.publish(String(data=text))
        self.get_logger().info(text)

    def on_start(self, request, response):
        if self.worker is not None and self.worker.is_alive():
            response.success = False
            response.message = 'scan already running'
            return response
        self.stop_event.clear()
        self.worker = threading.Thread(target=self.run_scan, daemon=True)
        self.worker.start()
        response.success = True
        response.message = 'scan started'
        return response

    def on_stop(self, request, response):
        self.stop_event.set()
        self.base_target_yaw = None
        self.publish_base_zero()
        response.success = True
        response.message = 'stop requested'
        return response


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SceneScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop_event.set()
    node.publish_base_zero()
    if node.worker is not None:
        node.worker.join(timeout=5.0)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
