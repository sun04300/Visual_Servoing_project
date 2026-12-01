"""카메라 영상에서 특징점(픽셀 좌표)을 검출해 발행하는 노드.

Sub: /camera/image_raw   (sensor_msgs/Image)
Pub: /vs/features        (std_msgs/Float64MultiArray)  [u1, v1, u2, v2, ...]
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray


class FeatureDetector(Node):
    def __init__(self):
        super().__init__('feature_detector')
        self.declare_parameter('image_topic', '/camera/image_raw')
        image_topic = self.get_parameter('image_topic').value

        self.sub = self.create_subscription(Image, image_topic, self.image_callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/vs/features', 10)
        self.get_logger().info(f'Subscribing to {image_topic}')

    def image_callback(self, msg: Image):
        # TODO: cv_bridge로 OpenCV 이미지로 변환 후 마커/색상 등으로 특징점 검출
        #   from cv_bridge import CvBridge
        #   frame = CvBridge().imgmsg_to_cv2(msg, 'bgr8')
        features = []  # [u1, v1, u2, v2, ...]

        out = Float64MultiArray()
        out.data = [float(x) for x in features]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FeatureDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
