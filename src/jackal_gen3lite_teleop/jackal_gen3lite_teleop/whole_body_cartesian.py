#!/usr/bin/env python3
import math
import time

import numpy as np
import rclpy
from control_msgs.msg import JointJog
from geometry_msgs.msg import PoseStamped, TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool

from jackal_gen3lite_teleop import whole_body_core as core
from jackal_gen3lite_teleop.local_map import MapSnapshot, points_from_cloud

ARM_JOINTS = ['arm_0_joint_%d' % i for i in range(1, 7)]
CAMERA_LINK = 'camera_0_link'


class QuinticTrajectory:
    def __init__(self, start, goal, duration):
        self.start = np.array(start, dtype=float)
        self.goal = np.array(goal, dtype=float)
        self.duration = max(float(duration), 0.5)
        self.start_time = None
        self.p0 = self.start[:3, 3]
        self.p1 = self.goal[:3, 3]
        self.delta_p = self.p1 - self.p0
        self.rotation = Rotation.from_matrix(self.start[:3, :3])
        goal_rotation = Rotation.from_matrix(self.goal[:3, :3])
        self.rotvec = (self.rotation.inv() * goal_rotation).as_rotvec()
        self.axis_world = self.rotation.apply(self.rotvec)

    def at(self, now):
        if self.start_time is None:
            self.start_time = now
        tau = (now - self.start_time) / self.duration
        tau = min(max(tau, 0.0), 1.0)
        s = 10.0 * tau ** 3 - 15.0 * tau ** 4 + 6.0 * tau ** 5
        sd = (30.0 * tau ** 2 - 60.0 * tau ** 3 + 30.0 * tau ** 4) / self.duration
        position = self.p0 + self.delta_p * s
        rotation = self.rotation * Rotation.from_rotvec(self.rotvec * s)
        pose = np.eye(4)
        pose[:3, :3] = rotation.as_matrix()
        pose[:3, 3] = position
        linear_velocity = self.delta_p * sd
        angular_velocity = self.axis_world * sd
        return pose, linear_velocity, angular_velocity, tau


class WholeBodyCartesian(Node):
    def __init__(self):
        super().__init__('whole_body')
        self.declare_parameter('namespace', '/j100_0001')
        self.declare_parameter('odom_topic', 'ground_truth/odom')
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('input_timeout', 0.5)
        self.declare_parameter('kp_position', 1.5)
        self.declare_parameter('kp_rotation', 1.0)
        self.declare_parameter('kd_position', 0.4)
        self.declare_parameter('kd_rotation', 0.3)
        self.declare_parameter('max_camera_linear', 0.6)
        self.declare_parameter('max_camera_angular', 1.5)
        self.declare_parameter('max_base_linear', 0.5)
        self.declare_parameter('max_base_angular', 1.0)
        self.declare_parameter('max_joint', 1.0)
        self.declare_parameter('base_distance_gain', 2.0)
        self.declare_parameter('base_bearing_gain', 3.0)
        self.declare_parameter('base_distance_deadband', 0.01)
        self.declare_parameter('base_bearing_deadband', 0.03)
        self.declare_parameter('damping', 0.05)
        self.declare_parameter('position_tolerance', 0.02)
        self.declare_parameter('rotation_tolerance', 0.05)
        self.declare_parameter('trajectory_min_duration', 1.5)
        self.declare_parameter('trajectory_max_duration', 8.0)
        self.declare_parameter('target_position_threshold', 0.02)
        self.declare_parameter('target_rotation_threshold', 0.05)
        self.declare_parameter('replan_interval', 0.3)
        self.declare_parameter('max_base_accel', 1.5)
        self.declare_parameter('max_base_angular_accel', 3.0)
        self.declare_parameter('max_joint_accel', 3.0)
        self.declare_parameter('use_local_map', True)
        self.declare_parameter('map_cloud_topic', '/local_map/cloud')
        self.declare_parameter('map_resolution', 0.07)
        self.declare_parameter('map_timeout', 3.0)
        self.declare_parameter('obstacle_margin', 0.10)
        self.declare_parameter('lookahead', 0.20)

        ns = self.get_parameter('namespace').value.strip('/')
        self.ns = '/' + ns
        self.topic_timeout = float(self.get_parameter('input_timeout').value)
        self.kp_position = float(self.get_parameter('kp_position').value)
        self.kp_rotation = float(self.get_parameter('kp_rotation').value)
        self.kd_position = float(self.get_parameter('kd_position').value)
        self.kd_rotation = float(self.get_parameter('kd_rotation').value)
        self.max_camera_linear = float(self.get_parameter('max_camera_linear').value)
        self.max_camera_angular = float(self.get_parameter('max_camera_angular').value)
        self.max_base_linear = float(self.get_parameter('max_base_linear').value)
        self.max_base_angular = float(self.get_parameter('max_base_angular').value)
        self.max_joint = float(self.get_parameter('max_joint').value)
        self.base_distance_gain = float(self.get_parameter('base_distance_gain').value)
        self.base_bearing_gain = float(self.get_parameter('base_bearing_gain').value)
        self.base_distance_deadband = float(self.get_parameter('base_distance_deadband').value)
        self.base_bearing_deadband = float(self.get_parameter('base_bearing_deadband').value)
        self.damping = float(self.get_parameter('damping').value)
        self.position_tolerance = float(self.get_parameter('position_tolerance').value)
        self.rotation_tolerance = float(self.get_parameter('rotation_tolerance').value)
        self.min_duration = float(self.get_parameter('trajectory_min_duration').value)
        self.max_duration = float(self.get_parameter('trajectory_max_duration').value)
        self.target_position_threshold = float(self.get_parameter('target_position_threshold').value)
        self.target_rotation_threshold = float(self.get_parameter('target_rotation_threshold').value)
        self.replan_interval = float(self.get_parameter('replan_interval').value)
        self.max_base_accel = float(self.get_parameter('max_base_accel').value)
        self.max_base_angular_accel = float(self.get_parameter('max_base_angular_accel').value)
        self.max_joint_accel = float(self.get_parameter('max_joint_accel').value)
        self.use_local_map = bool(self.get_parameter('use_local_map').value)
        self.map_resolution = float(self.get_parameter('map_resolution').value)
        self.map_timeout = float(self.get_parameter('map_timeout').value)
        self.obstacle_margin = float(self.get_parameter('obstacle_margin').value)
        self.lookahead = float(self.get_parameter('lookahead').value)

        self.robot = None
        self.base = None
        self.joints = None
        self.target = None
        self.target_time = 0.0
        self.odom_time = 0.0
        self.joints_time = 0.0
        self.description_time = 0.0
        self.servo_message = ''
        self.enabled = False
        self.servo_mode_ready = False
        self.servo_future = None
        self.servo_time = 0.0
        self.trajectory = None
        self.trajectory_start_time = 0.0
        self.last_command = np.zeros(8)
        self.previous_camera = None
        self.previous_camera_time = 0.0
        self.last_status = ''
        self.last_status_time = 0.0
        self.static_world = core.World()
        self.live_map = MapSnapshot(self.map_resolution)
        self.live_map_time = 0.0
        self.live_map_points = 0

        self.base_publisher = self.create_publisher(TwistStamped, self.ns + '/cmd_vel', 10)
        self.arm_publisher = self.create_publisher(JointJog, self.ns + '/servo_node/delta_joint_cmds', 10)
        self.status_publisher = self.create_publisher(String, '~/status', 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, self.ns + '/robot_description', self.on_description, latched)
        self.create_subscription(PoseStamped, '/camera_target_pose', self.on_target, 10)
        self.create_subscription(Odometry, self.ns + '/' + self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.create_subscription(JointState, self.ns + '/platform/joint_states', self.on_joints, 10)
        self.create_subscription(ServoStatus, self.ns + '/servo_node/status', self.on_servo_status, 10)
        self.create_subscription(PointCloud2, self.get_parameter('map_cloud_topic').value, self.on_map_cloud, 10)

        self.switch_client = self.create_client(ServoCommandType, self.ns + '/servo_node/switch_command_type')
        self.create_service(SetBool, '~/enable', self.on_enable)

        rate = float(self.get_parameter('rate').value)
        self.create_timer(1.0 / rate, self.on_timer)
        self.report('disabled. enable with: ros2 service call /whole_body/enable std_srvs/srv/SetBool "{data: true}"')

    def on_description(self, msg):
        try:
            self.robot = core.Robot(msg.data)
            self.description_time = time.monotonic()
        except Exception as exc:
            self.report('failed to parse robot description: %s' % exc)

    def on_target(self, msg):
        self.target = core.make_pose(
            [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
            [msg.pose.orientation.x, msg.pose.orientation.y,
             msg.pose.orientation.z, msg.pose.orientation.w])
        self.target_time = time.monotonic()

    def on_odom(self, msg):
        quaternion = msg.pose.pose.orientation
        rotation = Rotation.from_quat(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        yaw = rotation.as_euler('xyz')[2]
        self.base = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        self.odom_time = time.monotonic()

    def on_joints(self, msg):
        positions = []
        for name in ARM_JOINTS:
            try:
                positions.append(msg.position[msg.name.index(name)])
            except ValueError:
                return
        self.joints = np.array(positions, dtype=float)
        self.joints_time = time.monotonic()

    def on_servo_status(self, msg):
        self.servo_message = msg.message

    def on_map_cloud(self, msg):
        points = points_from_cloud(msg)
        if points is None:
            return
        self.live_map.update(points)
        self.live_map_points = len(points)
        self.live_map_time = time.monotonic()

    def active_world(self, now):
        if (self.use_local_map and self.live_map_points and
                now - self.live_map_time <= self.map_timeout):
            return self.live_map
        return self.static_world

    def on_enable(self, request, response):
        self.enabled = bool(request.data)
        self.last_command = np.zeros(8)
        if self.enabled:
            self.trajectory = None
            self.report('enabled')
        else:
            self.stop('disabled')
            self.report('disabled')
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled'
        return response

    def report(self, text):
        now = time.monotonic()
        if text == self.last_status and now - self.last_status_time < 1.0:
            return
        if now - self.last_status_time < 0.5:
            return
        self.last_status = text
        self.last_status_time = now
        self.status_publisher.publish(String(data=text))

    def update_servo_mode(self):
        if self.servo_mode_ready:
            return True
        if self.servo_future is not None:
            if not self.servo_future.done():
                return False
            response = self.servo_future.result()
            self.servo_future = None
            if response is not None and response.success:
                self.servo_mode_ready = True
                return True
        if time.monotonic() - self.servo_time < 1.0:
            return False
        if not self.switch_client.service_is_ready():
            return False
        self.servo_time = time.monotonic()
        request = ServoCommandType.Request()
        request.command_type = ServoCommandType.Request.JOINT_JOG
        self.servo_future = self.switch_client.call_async(request)
        return False

    def current_camera(self):
        return core.base_matrix(self.base) @ self.robot.camera(self.joints)

    def target_changed(self, now):
        if self.trajectory is None:
            return True
        if now - self.trajectory_start_time < self.replan_interval:
            return False
        position, rotation = core.pose_error(self.trajectory.goal, self.target)
        return (np.linalg.norm(position) > self.target_position_threshold or
                np.linalg.norm(rotation) > self.target_rotation_threshold)

    def start_trajectory(self, now):
        start = self.current_camera()
        position, rotation = core.pose_error(start, self.target)
        distance = float(np.linalg.norm(position))
        angle = float(np.linalg.norm(rotation))
        duration = max(distance / self.max_camera_linear,
                       angle / self.max_camera_angular,
                       self.min_duration)
        duration = min(duration, self.max_duration)
        self.trajectory = QuinticTrajectory(start, self.target, duration)
        self.trajectory_start_time = now
        self.report('moving to target: %.2f m, %.2f rad' % (distance, angle))

    def jacobian(self):
        frames, axes = self.robot.frames(self.joints)
        world = core.base_matrix(self.base)
        rotation = world[:3, :3]
        base_position = world[:3, 3]
        camera = frames[CAMERA_LINK]
        camera_position = rotation @ camera[:3, 3] + base_position
        jacobian = np.zeros((6, 8))
        yaw = self.base[2]
        jacobian[:3, 0] = [math.cos(yaw), math.sin(yaw), 0.0]
        r = camera_position - base_position
        jacobian[:3, 1] = [-r[1], r[0], 0.0]
        jacobian[5, 1] = 1.0
        for index, (axis, origin) in enumerate(axes):
            axis_world = rotation @ axis
            origin_world = rotation @ origin + base_position
            jacobian[:3, index + 2] = np.cross(axis_world, camera_position - origin_world)
            jacobian[3:, index + 2] = axis_world
        return jacobian

    def command(self, now):
        if self.robot is None or self.base is None or self.joints is None:
            self.stop('waiting for robot state')
            return
        if self.target is None:
            self.stop('waiting for /camera_target_pose')
            return
        if (now - self.odom_time > self.topic_timeout or
                now - self.joints_time > self.topic_timeout or
                now - self.target_time > self.topic_timeout):
            self.stop('waiting for fresh inputs')
            return
        if not self.update_servo_mode():
            self.stop('waiting for Servo JOINT_JOG')
            return

        if self.target_changed(now):
            self.start_trajectory(now)

        desired, linear_feedforward, angular_feedforward, tau = self.trajectory.at(now)
        current = self.current_camera()
        dt_camera = now - self.previous_camera_time
        actual_linear = np.zeros(3)
        actual_angular = np.zeros(3)
        if self.previous_camera is not None and 0.0 < dt_camera < 1.0:
            actual_linear = (current[:3, 3] - self.previous_camera[:3, 3]) / dt_camera
            rotation_delta = Rotation.from_matrix(
                current[:3, :3] @ self.previous_camera[:3, :3].T).as_rotvec()
            actual_angular = rotation_delta / dt_camera
        position_error, rotation_error = core.pose_error(current, desired)
        desired_twist = np.concatenate([
            linear_feedforward + self.kp_position * position_error
            + self.kd_position * (linear_feedforward - actual_linear),
            angular_feedforward + self.kp_rotation * rotation_error
            + self.kd_rotation * (angular_feedforward - actual_angular)])
        linear_norm = np.linalg.norm(desired_twist[:3])
        angular_norm = np.linalg.norm(desired_twist[3:])
        if linear_norm > self.max_camera_linear:
            desired_twist[:3] *= self.max_camera_linear / linear_norm
        if angular_norm > self.max_camera_angular:
            desired_twist[3:] *= self.max_camera_angular / angular_norm

        dt = 1.0 / float(self.get_parameter('rate').value)
        target_in_base = np.linalg.inv(core.base_matrix(self.base)) @ self.target
        target_x = float(target_in_base[0, 3]) - core.ARM_OFFSET_X
        target_y = float(target_in_base[1, 3])
        bearing = math.atan2(target_y, target_x)
        distance = math.hypot(target_x, target_y)
        low, high = core.comfort_range(float(self.target[2, 3]))
        desired_distance = float(np.clip(distance, low, high))
        distance_error = distance - desired_distance
        if abs(distance_error) < self.base_distance_deadband:
            distance_error = 0.0
        if abs(bearing) < self.base_bearing_deadband:
            bearing = 0.0
        base_velocity = np.zeros(2)
        base_velocity[0] = np.clip(
            self.base_distance_gain * distance_error * math.cos(bearing),
            -self.max_base_linear, self.max_base_linear)
        base_velocity[1] = np.clip(
            self.base_bearing_gain * bearing,
            -self.max_base_angular, self.max_base_angular)
        base_steps = np.array([self.max_base_accel, self.max_base_angular_accel]) * dt
        base_velocity = self.last_command[:2] + np.clip(
            base_velocity - self.last_command[:2], -base_steps, base_steps)

        jacobian = self.jacobian()
        arm_twist = desired_twist - jacobian[:, :2] @ base_velocity
        arm_matrix = jacobian[:, 2:] @ jacobian[:, 2:].T + self.damping ** 2 * np.eye(6)
        arm_pseudo_inverse = jacobian[:, 2:].T @ np.linalg.inv(arm_matrix)
        joint_velocity = arm_pseudo_inverse @ arm_twist
        joint_velocity = np.clip(joint_velocity, -self.max_joint, self.max_joint)
        joint_steps = self.max_joint_accel * dt
        joint_velocity = self.last_command[2:] + np.clip(
            joint_velocity - self.last_command[2:], -joint_steps, joint_steps)
        for index in range(6):
            if self.joints[index] > self.robot.upper[index]:
                joint_velocity[index] = -0.3
            elif self.joints[index] < self.robot.lower[index]:
                joint_velocity[index] = 0.3
            elif joint_velocity[index] > 0.0 and self.joints[index] > self.robot.upper[index] - 0.05:
                joint_velocity[index] = 0.0
            elif joint_velocity[index] < 0.0 and self.joints[index] < self.robot.lower[index] + 0.05:
                joint_velocity[index] = 0.0
        velocity = np.concatenate([base_velocity, joint_velocity])
        world = self.active_world(now)
        current_check = core.clearances(self.robot, world, self.base, self.joints)
        predicted_base, predicted_q = core.integrate(
            self.base, self.joints, velocity, self.lookahead)
        predicted_check = core.clearances(
            self.robot, world, predicted_base, predicted_q)
        blocked = None
        if (predicted_check['obstacle'] < self.obstacle_margin and
                predicted_check['obstacle'] < current_check['obstacle'] - 0.002):
            blocked = 'close to %s (%.3f m)' % (
                predicted_check['name'], predicted_check['obstacle'])
        elif (predicted_check['floor'] < core.FLOOR_MARGIN and
                predicted_check['floor'] < current_check['floor'] - 0.002):
            blocked = 'close to floor (%.3f m)' % predicted_check['floor']
        elif (predicted_check['body'] < core.BODY_MARGIN and
                predicted_check['body'] < current_check['body'] - 0.002):
            blocked = 'arm close to body (%.3f m)' % predicted_check['body']
        if blocked is not None:
            self.stop('blocked: %s' % blocked)
            return

        self.previous_camera = current.copy()
        self.previous_camera_time = now

        position_error_now, rotation_error_now = core.pose_error(current, self.target)
        body = core.body_clearance(*self.robot.arm_spheres(self.joints))
        if (tau >= 1.0 and
                np.linalg.norm(position_error_now) < self.position_tolerance and
                np.linalg.norm(rotation_error_now) < self.rotation_tolerance and
                distance >= low - self.base_distance_deadband and
                body >= core.BODY_MARGIN):
            self.stop('reached target')
            return

        self.last_command = velocity.copy()
        self.publish_command(velocity)
        self.report('tracking: error %.3f m, %.3f rad' % (
            np.linalg.norm(position_error_now), np.linalg.norm(rotation_error_now)))

    def publish_command(self, velocity):
        stamp = self.get_clock().now().to_msg()
        base = TwistStamped()
        base.header.stamp = stamp
        base.header.frame_id = 'base_link'
        base.twist.linear.x = float(velocity[0])
        base.twist.angular.z = float(velocity[1])
        self.base_publisher.publish(base)
        arm = JointJog()
        arm.header.stamp = stamp
        arm.header.frame_id = 'arm_0_base_link'
        arm.joint_names = ARM_JOINTS
        arm.velocities = [float(value) for value in velocity[2:]]
        self.arm_publisher.publish(arm)

    def stop(self, reason):
        self.last_command = np.zeros(8)
        self.publish_command(np.zeros(8))
        self.report(reason)

    def on_timer(self):
        now = time.monotonic()
        if not self.enabled:
            self.stop('disabled')
            return
        self.command(now)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = WholeBodyCartesian()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop('shutting down')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
