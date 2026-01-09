import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from cv_bridge import CvBridge
import cv2
import numpy as np
from ultralytics import YOLO

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')

        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('confidence_threshold', 0.65)
        self.declare_parameter('camera_topic', '/camera/image_raw')

        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.conf_thresh = self.get_parameter('confidence_threshold').get_parameter_value().double_value


        # Loading YOLO
        self.get_logger().info(f"Loading YOLO Model: {model_path}")
        try:
            self.model = YOLO(model=model_path)
            self.model(np.zeros((640, 640, 3), dtype=np.uint8))
            self.get_logger().info("Model Loaded Successfully")
        except Exception as e:
            self.get_logger().info(f"Failed to load logger: {e}")

        # --- SETUP ---
        self.bridge = CvBridge()

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # TODO:
        # Subscriptions : Camera Data
        # Publishers : Detection Data, Debug Image
        # Callback : image

        # SUBS
        # Camera Data
        self.sub = self.create_subscription(
            Image,
            self.get_parameter('camera_topic').get_parameter_value().string_value,
            self.image_cb,
            qos_sensor
        )

        # PUBS
        # Detection data
        self.pub = self.create_publisher(Float32MultiArray, '/perception/target_data', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 10)

    def image_cb(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            results = self.model(cv_image, verbose=False)

            target_msg = Float32MultiArray()
            highest_conf = 0.0
            best_det = None

            for r in results:
                boxes = r.boxes
                for box in boxes:
                    conf = float(box.conf[0])
                    cls = int(box.cls[0])

                    if conf > self.conf_thresh:
                        if conf > highest_conf:
                            highest_conf = conf
                            xywh = box.xywh[0].cpu().numpy()
                            best_det = [float(cls), conf, xywh[0], xywh[1], xywh[2], xywh[3]]

            if best_det:
                target_msg.data = best_det
                self.pub.publish(target_msg)

                u, v, w, h = int(best_det[2]), int(best_det[3]), int(best_det[4]), int(best_det[5])
                cv2.rectangle(cv_image, (u-w//2, v-h//2), (u+w//2, v+h//2), (0, 255, 0), 2)
                cv2.circle(cv_image, (u, v), 5, (0, 0, 255), -1)
                
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8'))

        except Exception as e:
            self.get_logger().info(f"Inference Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()