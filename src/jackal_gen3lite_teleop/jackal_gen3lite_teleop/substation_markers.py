import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from jackal_gen3lite_teleop.substation_spec import build_items


class SubstationMarkers(Node):
    def __init__(self):
        super().__init__('substation_markers')
        self.declare_parameter('frame', 'odom')
        frame = self.get_parameter('frame').value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, 'substation', qos)
        array = MarkerArray()
        for index, item in enumerate(build_items()):
            marker = Marker()
            marker.header.frame_id = frame
            marker.ns = 'substation'
            marker.id = index
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, item['pos'])
            marker.pose.orientation.w = 1.0
            marker.scale.x, marker.scale.y, marker.scale.z = map(float, item['size'])
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = map(float, item['color'])
            array.markers.append(marker)
        self.publisher.publish(array)


def main():
    rclpy.init()
    node = SubstationMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
