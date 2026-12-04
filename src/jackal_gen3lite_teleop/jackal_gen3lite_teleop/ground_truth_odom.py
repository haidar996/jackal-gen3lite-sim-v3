import json
import math
import threading

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TransformStamped
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

COLORS = [
    (0.9, 0.2, 0.2), (0.2, 0.8, 0.2), (0.2, 0.4, 0.9), (0.9, 0.7, 0.1),
    (0.8, 0.2, 0.8), (0.1, 0.8, 0.8), (0.9, 0.5, 0.2), (0.6, 0.6, 0.6),
]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_matrix(position, orientation):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([
        orientation.x, orientation.y, orientation.z, orientation.w]).as_matrix()
    matrix[:3, 3] = [position.x, position.y, position.z]
    return matrix


class GroundTruthOdom(Node):
    def __init__(self):
        super().__init__('ground_truth_odom')
        self.declare_parameter('world', 'empty')
        self.declare_parameter('robot_namespace', 'j100_0001')
        self.declare_parameter('model_name', '')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('publish_links', True)

        world = self.get_parameter('world').value
        namespace = self.get_parameter('robot_namespace').value.strip('/')
        self.model_name = self.get_parameter('model_name').value or namespace + '/robot'
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.links_enabled = bool(self.get_parameter('publish_links').value)
        rate = float(self.get_parameter('rate').value)

        self.topic = '/world/%s/dynamic_pose/info' % world
        self.lock = threading.Lock()
        self.latest = None
        self.previous = None

        self.odom_publisher = self.create_publisher(Odometry, 'ground_truth/odom', 10)
        self.markers_publisher = self.create_publisher(MarkerArray, 'ground_truth/link_poses', 10)
        self.json_publisher = self.create_publisher(String, 'ground_truth/link_poses_json', 10)
        self.tf_publisher = self.create_publisher(TFMessage, 'tf', 100)

        self.gz_node = GzNode()
        if self.gz_node.subscribe(Pose_V, self.topic, self.on_pose_v):
            self.get_logger().info('ground truth topic: ' + self.topic)
        else:
            self.get_logger().error('could not subscribe to ' + self.topic)

        self.create_timer(1.0 / rate, self.publish)

    def on_pose_v(self, msg):
        copy = Pose_V()
        copy.CopyFrom(msg)
        with self.lock:
            self.latest = copy

    def publish(self):
        with self.lock:
            msg = self.latest
        if msg is None:
            return
        model = None
        for pose in msg.pose:
            if pose.name == self.model_name:
                model = pose
                break
        if model is None:
            for pose in msg.pose:
                if pose.name.endswith('/robot'):
                    model = pose
                    break
        if model is None:
            self.get_logger().warning(
                'model %s not in %s' % (self.model_name, self.topic),
                throttle_duration_sec=5.0)
            return

        stamp = self.get_clock().now().to_msg()
        model_matrix = pose_matrix(model.position, model.orientation)
        self.publish_tf(stamp, model_matrix)
        self.publish_odom(stamp, model_matrix)
        if self.links_enabled:
            self.publish_links(stamp, msg, model, model_matrix)

    def publish_tf(self, stamp, matrix):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = float(matrix[0, 3])
        transform.transform.translation.y = float(matrix[1, 3])
        transform.transform.translation.z = float(matrix[2, 3])
        quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])
        self.tf_publisher.publish(TFMessage(transforms=[transform]))

    def publish_odom(self, stamp, matrix):
        x, y, z = (float(v) for v in matrix[:3, 3])
        yaw = math.atan2(matrix[1, 0], matrix[0, 0])
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        odom.pose.pose.orientation.x = float(quaternion[0])
        odom.pose.pose.orientation.y = float(quaternion[1])
        odom.pose.pose.orientation.z = float(quaternion[2])
        odom.pose.pose.orientation.w = float(quaternion[3])

        now = stamp.sec + 1e-9 * stamp.nanosec
        if self.previous is not None:
            previous_time, previous_x, previous_y, previous_yaw = self.previous
            dt = now - previous_time
            if 0.0 < dt < 1.0:
                dx = x - previous_x
                dy = y - previous_y
                odom.twist.twist.linear.x = (
                    dx * math.cos(yaw) + dy * math.sin(yaw)) / dt
                odom.twist.twist.angular.z = wrap(yaw - previous_yaw) / dt
        self.previous = (now, x, y, yaw)
        self.odom_publisher.publish(odom)

    def publish_links(self, stamp, msg, model, model_matrix):
        markers = MarkerArray()
        data = []
        index = 0
        for pose in msg.pose:
            if pose.name == model.name:
                continue
            relative = pose_matrix(pose.position, pose.orientation)
            world = model_matrix @ relative
            position = world[:3, 3]
            quaternion = Rotation.from_matrix(world[:3, :3]).as_quat()
            data.append({
                'name': pose.name,
                'position': [round(float(v), 6) for v in position],
                'orientation': [round(float(v), 6) for v in quaternion],
            })
            color = COLORS[index % len(COLORS)]

            arrow = Marker()
            arrow.header.stamp = stamp
            arrow.header.frame_id = self.odom_frame
            arrow.ns = 'ground_truth_links'
            arrow.id = index * 2
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = float(position[0])
            arrow.pose.position.y = float(position[1])
            arrow.pose.position.z = float(position[2])
            arrow.pose.orientation.x = float(quaternion[0])
            arrow.pose.orientation.y = float(quaternion[1])
            arrow.pose.orientation.z = float(quaternion[2])
            arrow.pose.orientation.w = float(quaternion[3])
            arrow.scale.x = 0.08
            arrow.scale.y = 0.012
            arrow.scale.z = 0.024
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (*color, 1.0)
            arrow.lifetime = Duration(sec=1)
            markers.markers.append(arrow)

            text = Marker()
            text.header.stamp = stamp
            text.header.frame_id = self.odom_frame
            text.ns = 'ground_truth_labels'
            text.id = index
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = float(position[0])
            text.pose.position.y = float(position[1])
            text.pose.position.z = float(position[2]) + 0.05
            text.pose.orientation.w = 1.0
            text.scale.z = 0.035
            text.color.r, text.color.g, text.color.b, text.color.a = 1.0, 1.0, 1.0, 0.9
            text.text = pose.name
            text.lifetime = Duration(sec=1)
            markers.markers.append(text)
            index += 1

        self.markers_publisher.publish(markers)
        self.json_publisher.publish(String(data=json.dumps(data, separators=(',', ':'))))


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.gz_node.unsubscribe(node.topic)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
