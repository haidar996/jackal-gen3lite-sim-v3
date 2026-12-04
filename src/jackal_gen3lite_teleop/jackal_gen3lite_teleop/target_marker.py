import rclpy
from geometry_msgs.msg import PoseStamped
from interactive_markers import InteractiveMarkerServer
from rclpy.node import Node
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker


class TargetMarker(Node):
    def __init__(self):
        super().__init__('target_marker')
        self.declare_parameter('frame', 'odom')
        self.declare_parameter('start', [1.0, 0.0, 0.6])
        self.frame = self.get_parameter('frame').value
        start = self.get_parameter('start').value
        self.publisher = self.create_publisher(PoseStamped, 'camera_target_pose', 10)
        self.server = InteractiveMarkerServer(self, 'camera_target')
        self.pose = PoseStamped()
        self.pose.header.frame_id = self.frame
        self.pose.pose.position.x, self.pose.pose.position.y, self.pose.pose.position.z = start
        self.pose.pose.orientation.w = 1.0
        self.server.insert(self.build_marker(), feedback_callback=self.on_feedback)
        self.server.applyChanges()
        self.create_timer(0.1, self.publish_pose)

    def build_marker(self):
        marker = InteractiveMarker()
        marker.header.frame_id = self.frame
        marker.name = 'camera_target'
        marker.description = 'Camera target'
        marker.scale = 0.35
        marker.pose = self.pose.pose

        arrow = Marker()
        arrow.type = Marker.ARROW
        arrow.scale.x = 0.3
        arrow.scale.y = 0.05
        arrow.scale.z = 0.05
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.5, 0.0, 0.9
        body = InteractiveMarkerControl()
        body.always_visible = True
        body.interaction_mode = InteractiveMarkerControl.MOVE_ROTATE_3D
        body.name = 'move_rotate'
        body.markers.append(arrow)
        marker.controls.append(body)

        for axis, (w, x, y, z) in (('x', (1, 1, 0, 0)), ('y', (1, 0, 0, 1)), ('z', (1, 0, 1, 0))):
            move = InteractiveMarkerControl()
            move.name = 'move_' + axis
            move.orientation.w, move.orientation.x = float(w), float(x)
            move.orientation.y, move.orientation.z = float(y), float(z)
            move.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            marker.controls.append(move)
            rotate = InteractiveMarkerControl()
            rotate.name = 'rotate_' + axis
            rotate.orientation = move.orientation
            rotate.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            marker.controls.append(rotate)
        return marker

    def on_feedback(self, feedback):
        self.pose.pose = feedback.pose

    def publish_pose(self):
        self.pose.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.pose)


def main():
    rclpy.init()
    node = TargetMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
