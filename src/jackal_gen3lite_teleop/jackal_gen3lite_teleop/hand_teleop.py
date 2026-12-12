#!/usr/bin/env python3
import threading
import time

import cv2
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import TwistStamped
from moveit_msgs.srv import ServoCommandType
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

from jackal_gen3lite_teleop.hand_backend import MediaPipeBackend
from jackal_gen3lite_teleop.hand_gestures import GestureClassifier
from jackal_gen3lite_teleop.hand_overlay import (
    COLORS,
    draw_hand,
    draw_hud,
    draw_marker,
    draw_message,
)

ARM_JOINTS = [
    'arm_0_joint_1',
    'arm_0_joint_2',
    'arm_0_joint_3',
    'arm_0_joint_4',
    'arm_0_joint_5',
    'arm_0_joint_6',
]

READY_POSE = [0.0, 0.6, 1.8, 0.0, 0.9, 0.0]

LINEAR_AXES = {'x': 0, 'y': 1, 'z': 2}
ANGULAR_AXES = {'roll': 0, 'pitch': 1, 'yaw': 2}


def open_camera(index, width, height):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError('could not open camera %d' % index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


class HandTeleop(Node):
    def __init__(self):
        super().__init__('hand_teleop')

        self.declare_parameter('base_topic', '/j100_0001/cmd_vel')
        self.declare_parameter('servo_twist_topic', '/j100_0001/servo_node/delta_twist_cmds')
        self.declare_parameter('servo_switch_service', '/j100_0001/servo_node/switch_command_type')
        self.declare_parameter('servo_pause_service', '/j100_0001/servo_node/pause_servo')
        self.declare_parameter('arm_traj_action', '/j100_0001/arm_0_joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('gripper_action', '/j100_0001/arm_0_gripper_controller/gripper_cmd')
        self.declare_parameter('gripper_open', 0.0)
        self.declare_parameter('gripper_close', 0.8)
        self.declare_parameter('gripper_effort', 10.0)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('arm_frame', 'arm_0_base_link')
        self.declare_parameter('linear_speed', 0.5)
        self.declare_parameter('angular_speed', 1.0)
        self.declare_parameter('arm_linear_speed', 0.08)
        self.declare_parameter('arm_angular_speed', 0.4)
        self.declare_parameter('rate', 25.0)
        self.declare_parameter('command_timeout', 0.25)
        self.declare_parameter('ready_on_start', True)

        self.declare_parameter('camera', 0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('model_path', '')
        self.declare_parameter('sign_mode', 'height')
        self.declare_parameter('mirror', True)
        self.declare_parameter('swap_handedness', False)
        self.declare_parameter('min_score', 0.5)
        self.declare_parameter('headless', False)

        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.arm_linear_speed = float(self.get_parameter('arm_linear_speed').value)
        self.arm_angular_speed = float(self.get_parameter('arm_angular_speed').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        self.rate = float(self.get_parameter('rate').value)
        self.base_frame = self.get_parameter('base_frame').value
        self.arm_frame = self.get_parameter('arm_frame').value
        self.gripper_effort = float(self.get_parameter('gripper_effort').value)
        self.gripper_positions = {
            'open': float(self.get_parameter('gripper_open').value),
            'close': float(self.get_parameter('gripper_close').value),
        }
        self.ready_on_start = bool(self.get_parameter('ready_on_start').value)
        self.camera = int(self.get_parameter('camera').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.model_path = self.get_parameter('model_path').value or None
        self.sign_mode = self.get_parameter('sign_mode').value
        self.mirror = bool(self.get_parameter('mirror').value)
        self.swap_handedness = bool(self.get_parameter('swap_handedness').value)
        self.min_score = float(self.get_parameter('min_score').value)
        self.headless = bool(self.get_parameter('headless').value)

        self.base_publisher = self.create_publisher(
            TwistStamped, self.get_parameter('base_topic').value, 10)
        self.arm_publisher = self.create_publisher(
            TwistStamped, self.get_parameter('servo_twist_topic').value, 10)

        self.arm_client = ActionClient(
            self, FollowJointTrajectory, self.get_parameter('arm_traj_action').value)
        self.gripper_client = ActionClient(
            self, GripperCommand, self.get_parameter('gripper_action').value)
        self.switch_client = self.create_client(
            ServoCommandType, self.get_parameter('servo_switch_service').value)
        self.pause_client = self.create_client(
            SetBool, self.get_parameter('servo_pause_service').value)

        self.lock = threading.Lock()
        self.latest_command = None
        self.latest_time = 0.0
        self.latest_frame = None
        self.fps = 0.0
        self.base_neutral = None
        self.pending_gripper = None
        self.message = ''
        self.message_until = 0.0
        self.calibrate_request = False
        self.reset_request = False
        self.quit = threading.Event()

        self.arm_was_active = False
        self.twist_mode_ready = False
        self.twist_mode_future = None
        self.twist_mode_time = 0.0

        self.capture_thread = None

    def set_servo_paused(self, paused):
        if not self.pause_client.service_is_ready():
            self.pause_client.wait_for_service(timeout_sec=1.0)
        if not self.pause_client.service_is_ready():
            return False

        request = SetBool.Request()
        request.data = paused
        future = self.pause_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        response = future.result()
        return response is not None and response.success

    def go_to_ready_pose(self):
        paused = self.set_servo_paused(True)
        try:
            if not self.arm_client.wait_for_server(timeout_sec=3.0):
                self.get_logger().warn('arm trajectory action not available')
                return

            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = ARM_JOINTS
            point = JointTrajectoryPoint()
            point.positions = READY_POSE
            point.time_from_start = Duration(sec=3)
            goal.trajectory.points = [point]

            send_future = self.arm_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=3.0)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().warn('ready pose goal rejected')
                return

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=8.0)
        finally:
            if paused:
                self.set_servo_paused(False)

    def update_twist_mode(self):
        if self.twist_mode_ready:
            if not self.switch_client.service_is_ready():
                self.twist_mode_ready = False
            return

        if self.twist_mode_future is not None:
            if not self.twist_mode_future.done():
                return
            response = self.twist_mode_future.result()
            self.twist_mode_future = None
            if response is not None and response.success:
                self.twist_mode_ready = True
                return

        if time.monotonic() - self.twist_mode_time < 1.0:
            return
        if not self.switch_client.service_is_ready():
            return

        self.twist_mode_time = time.monotonic()
        request = ServoCommandType.Request()
        request.command_type = ServoCommandType.Request.TWIST
        self.twist_mode_future = self.switch_client.call_async(request)

    def capture_loop(self):
        backend = None
        cap = None
        try:
            cap = open_camera(self.camera, self.width, self.height)
            backend = MediaPipeBackend(
                model_path=self.model_path,
                running_mode='video',
                mirror=self.mirror,
                swap_handedness=self.swap_handedness or None,
            )
            classifier = GestureClassifier(sign_mode=self.sign_mode, min_score=self.min_score)

            fps = 0.0
            previous = time.perf_counter()

            while not self.quit.is_set():
                ok, frame = cap.read()
                if not ok:
                    self.get_logger().warn('camera read failed')
                    time.sleep(0.05)
                    continue

                hands = backend.process(frame)

                with self.lock:
                    do_calibrate = self.calibrate_request
                    do_reset = self.reset_request
                    self.calibrate_request = False
                    self.reset_request = False

                if do_reset:
                    classifier.reset()
                    self.set_message('classifier reset', 1.5)
                if do_calibrate:
                    classifier.calibrate(hands)
                    text = 'calibrated' if classifier.calibrated else 'show both hands'
                    self.set_message(text, 1.5)

                command = classifier.update(hands)

                now = time.perf_counter()
                delta = max(now - previous, 1e-6)
                previous = now
                fps = 0.9 * fps + 0.1 / delta

                display = cv2.flip(frame, 1) if self.mirror else frame.copy()
                for observation in hands:
                    draw_hand(display, observation, COLORS.get(observation.label, (200, 200, 200)))

                neutral = None if classifier.base_neutral is None else classifier.base_neutral.copy()

                with self.lock:
                    self.latest_command = command
                    self.latest_time = time.monotonic()
                    self.latest_frame = display
                    self.fps = fps
                    self.base_neutral = neutral
                    if command.gripper is not None:
                        self.pending_gripper = command.gripper
        except Exception as error:
            self.get_logger().error('capture thread stopped: %s' % error)
            self.quit.set()
        finally:
            if backend is not None:
                backend.close()
            if cap is not None:
                cap.release()

    def set_message(self, text, duration):
        with self.lock:
            self.message = text
            self.message_until = time.monotonic() + duration

    def start_capture(self):
        self.capture_thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.capture_thread.start()

    def shutdown_capture(self):
        self.quit.set()
        if self.capture_thread is not None:
            self.capture_thread.join(timeout=3.0)

    def publish_base(self, stamp, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = linear * self.linear_speed
        msg.twist.angular.z = angular * self.angular_speed
        self.base_publisher.publish(msg)

    def arm_twist(self, command):
        linear = [0.0, 0.0, 0.0]
        angular = [0.0, 0.0, 0.0]
        if command is None or command.arm_axis is None or command.arm_value == 0.0:
            return linear, angular

        value = command.arm_value
        if command.arm_axis in LINEAR_AXES:
            linear[LINEAR_AXES[command.arm_axis]] = value * self.arm_linear_speed
        elif command.arm_axis in ANGULAR_AXES:
            angular[ANGULAR_AXES[command.arm_axis]] = value * self.arm_angular_speed
        return linear, angular

    def publish_arm(self, stamp, command):
        linear, angular = self.arm_twist(command)
        active = any(linear) or any(angular)

        if not active and not self.arm_was_active:
            return
        self.arm_was_active = active

        msg = TwistStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.arm_frame
        msg.twist.linear.x = linear[0]
        msg.twist.linear.y = linear[1]
        msg.twist.linear.z = linear[2]
        msg.twist.angular.x = angular[0]
        msg.twist.angular.y = angular[1]
        msg.twist.angular.z = angular[2]
        self.arm_publisher.publish(msg)

    def publish_once(self):
        self.update_twist_mode()

        now = time.monotonic()
        with self.lock:
            command = self.latest_command
            command_time = self.latest_time

        valid = (
            command is not None
            and now - command_time <= self.command_timeout
            and not command.stop_all
        )
        stamp = self.get_clock().now().to_msg()

        if valid:
            self.publish_base(stamp, command.base_linear, command.base_angular)
            self.publish_arm(stamp, command)
        else:
            self.publish_base(stamp, 0.0, 0.0)
            self.publish_arm(stamp, None)

    def publish_zeros(self):
        stamp = self.get_clock().now().to_msg()
        self.publish_base(stamp, 0.0, 0.0)
        self.arm_was_active = True
        self.publish_arm(stamp, None)

    def consume_gripper(self):
        with self.lock:
            which = self.pending_gripper
            self.pending_gripper = None
        if which is not None:
            self.send_gripper(which)

    def send_gripper(self, which):
        if not self.gripper_client.server_is_ready():
            self.get_logger().warn('gripper action server not available')
            return
        goal = GripperCommand.Goal()
        goal.command.position = self.gripper_positions[which]
        goal.command.max_effort = self.gripper_effort
        self.gripper_client.send_goal_async(goal)

    def display(self):
        with self.lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
            command = self.latest_command
            fps = self.fps
            neutral = None if self.base_neutral is None else self.base_neutral.copy()
            message = self.message if time.monotonic() < self.message_until else ''

        if frame is None or command is None:
            return

        draw_marker(frame, neutral)
        draw_hud(frame, command, fps, self.sign_mode, self.mirror)
        if message:
            draw_message(frame, message)

        cv2.imshow('Week 4 hand teleop', frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            self.quit.set()
        elif key == ord('c'):
            with self.lock:
                self.calibrate_request = True
        elif key == ord('r'):
            with self.lock:
                self.reset_request = True

    def stop(self):
        try:
            for _ in range(3):
                self.publish_zeros()
                time.sleep(0.02)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = HandTeleop()

    try:
        if node.ready_on_start:
            node.get_logger().info('moving arm to ready pose')
            node.go_to_ready_pose()
        node.update_twist_mode()
        node.start_capture()

        period = 1.0 / max(node.rate, 1.0)
        next_publish = time.monotonic()
        spin_timeout = 0.01 if node.headless else 0.003
        while rclpy.ok() and not node.quit.is_set():
            rclpy.spin_once(node, timeout_sec=spin_timeout)
            now = time.monotonic()
            if now >= next_publish:
                node.publish_once()
                next_publish = now + period
            node.consume_gripper()
            if not node.headless:
                node.display()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_capture()
        node.stop()
        if not node.headless:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
