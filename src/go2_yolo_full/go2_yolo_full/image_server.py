import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import cv2
import sys


class ImageServer(Node):
    def __init__(self, image_path):
        super().__init__('image_server')

        self.bridge = CvBridge()

        # ✅ publishers
        self.pub_img = self.create_publisher(Image, '/pc/image_input', 10)
        self.pub_switch = self.create_publisher(Bool, '/yolo/use_camera', 10)

        # ✅ charger image
        self.frame = cv2.imread(image_path)

        if self.frame is None:
            self.get_logger().error(f'❌ Image introuvable : {image_path}')
            return

        self.get_logger().info(f'✅ Image chargée : {image_path}')

        # ✅ flag pour envoyer le switch une seule fois
        self.switch_sent = False

        # ✅ timer
        self.timer = self.create_timer(0.5, self.send_image)

    def send_image(self):

        # ✅ envoyer switch (important)
        if not self.switch_sent:
            self.pub_switch.publish(Bool(data=False))
            self.switch_sent = True
            self.get_logger().info("✅ Mode IMAGE PC activé")

        # ✅ publier en BGR (important pour cohérence)
        try:
            msg = self.bridge.cv2_to_imgmsg(self.frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "pc_image"

            self.pub_img.publish(msg)
            self.get_logger().info('✅ Image envoyée au détecteur YOLO')

        except Exception as e:
            self.get_logger().warn(f'❌ Erreur publication image: {e}')


def main():
    rclpy.init()

    image_path = sys.argv[1] if len(sys.argv) > 1 else 'images/test.jpg'

    node = ImageServer(image_path)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

