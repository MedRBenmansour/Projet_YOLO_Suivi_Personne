import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import json
import numpy as np

# ✅ CAMERA GO2
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.video.video_client import VideoClient


class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')

        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')

        self.source = 'camera'

        # ✅ INIT GO2 CAMERA
        ChannelFactoryInitialize(0, "enxcc96e5a6ee50")

        self.video_client = VideoClient()
        self.video_client.SetTimeout(10.0)
        self.video_client.Init()

        # ✅ timer caméra (important pour stabilité)
        self.timer = self.create_timer(0.2, self.loop_go2_camera)

        # ✅ SUBSCRIBERS (mode image PC)
        self.sub_img = self.create_subscription(
            Image, '/pc/image_input', self.cb_pc_image, 10)

        self.sub_switch = self.create_subscription(
            Bool, '/yolo/use_camera', self.cb_switch, 10)

        # ✅ PUBLISHERS
        self.pub_det = self.create_publisher(String, '/detections', 10)
        self.pub_img = self.create_publisher(Image, '/yolo/image', 10)

        self.get_logger().info("✅ YOLO + Go2 Camera READY")

    # ✅ SWITCH CAMERA / IMAGE
    def cb_switch(self, msg):
        self.source = 'camera' if msg.data else 'pc_image'
        self.get_logger().info(f"Source: {self.source}")

    # ✅ IMAGE PC
    def cb_pc_image(self, msg):
        if self.source == 'pc_image':
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.process(frame)

    # ✅ LOOP CAMERA GO2
    def loop_go2_camera(self):
        if self.source != 'camera':
            return

        code, data = self.video_client.GetImageSample()

        if code != 0 or data is None:
            self.get_logger().warn("❌ camera Go2 inactive")
            return

        frame = cv2.imdecode(
            np.frombuffer(bytes(data), np.uint8),
            cv2.IMREAD_COLOR
        )

        if frame is None:
            self.get_logger().warn("❌ frame vide")
            return

        self.process(frame)

    # ✅ YOLO PROCESS
    def process(self, frame):
        results = self.model(frame, verbose=False)[0]
        h, w = frame.shape[:2]
        detections = []

        for box in results.boxes:
            cls_id = int(box.cls[0])
            label = self.model.names[cls_id]
            conf = float(box.conf[0])

            x1, y1, x2, y2 = map(int, box.xyxy[0])
            cx = (x1 + x2) // 2
            cy = (y1 + y2) // 2

            area = (x2 - x1) * (y2 - y1)
            rel_area = area / (w * h)

            detections.append({
                "label": label,
                "conf": round(conf, 2),
                "centroid": [cx, cy],
                "rel_area": round(rel_area, 4),
                "img_w": w,
                "img_h": h
            })

            # ✅ DRAW BOXES
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
            cv2.putText(frame, f"{label} {conf:.2f}",
                        (x1, y1 - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # ✅ PUBLISH DETECTIONS
        self.pub_det.publish(String(data=json.dumps(detections)))

        # ✅ ✅ ✅ PUBLICATION IMAGE (CORRECTE POUR RQT)
        try:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "go2_camera"

            self.pub_img.publish(msg)
        except Exception as e:
            self.get_logger().warn(f"image publish error: {e}")

        if detections:
            labels = [d['label'] for d in detections]
            self.get_logger().info(f"Detected: {labels}")


def main():
    rclpy.init()
    node = YoloDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

