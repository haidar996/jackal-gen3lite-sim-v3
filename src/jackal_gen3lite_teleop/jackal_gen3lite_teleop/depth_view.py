import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def colorize(depth, near, far):
    valid = np.isfinite(depth) & (depth > 0)
    scaled = np.log(np.clip(np.where(valid, depth, far), near, far) / near) / np.log(far / near)
    image = cv2.applyColorMap((255 * (1.0 - scaled)).astype(np.uint8), cv2.COLORMAP_TURBO)
    image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    image[~valid] = (40, 40, 40)
    return image


def add_scale(image, near, far):
    height, width = image.shape[:2]
    bar_width = width // 2
    left = (width - bar_width) // 2
    top = height - 44
    image[top - 8:, left - 70:left + bar_width + 70] = (0, 0, 0)
    ramp = np.geomspace(near, far, bar_width)[None, :]
    image[top:top + 14, left:left + bar_width] = colorize(np.repeat(ramp, 14, axis=0), near, far)
    for value in (near, 1.0, 2.0, 4.0, far):
        x = left + int(bar_width * np.log(value / near) / np.log(far / near))
        cv2.putText(image, '%g m' % value, (x - 18, top + 36), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return image


class DepthView(Node):
    def __init__(self):
        super().__init__('depth_view')
        self.declare_parameter('namespace', '/j100_0001')
        self.declare_parameter('near', 0.3)
        self.declare_parameter('far', 8.0)
        ns = self.get_parameter('namespace').value.strip('/')
        camera = '/' + ns + '/sensors/camera_0/depth/'
        self.near = self.get_parameter('near').value
        self.far = self.get_parameter('far').value
        self.publisher = self.create_publisher(Image, camera + 'image_color', 5)
        self.create_subscription(Image, camera + 'image', self.on_depth, qos_profile_sensor_data)

    def on_depth(self, msg):
        if self.publisher.get_subscription_count() == 0:
            return
        depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        image = add_scale(colorize(depth, self.near, self.far), self.near, self.far)
        out = Image()
        out.header = msg.header
        out.height, out.width = msg.height, msg.width
        out.encoding = 'rgb8'
        out.step = 3 * msg.width
        out.data = image.tobytes()
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = DepthView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
