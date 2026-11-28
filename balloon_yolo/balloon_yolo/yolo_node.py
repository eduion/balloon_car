import os
import json
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from ultralytics import YOLO

import cv2
import numpy as np


class BalloonYoloNode(Node):
    def __init__(self):
        super().__init__('balloon_yolo_node')

        # =========================
        # ROS2 parameters
        # =========================
        self.declare_parameter('model_name', 'balloon_yolov8n_best.pt')
        self.declare_parameter('image_topic', '/camera/image/compressed')
        self.declare_parameter('detection_topic', '/balloon_detection')
        self.declare_parameter('annotated_topic', '/yolo/image_annotated')

        self.declare_parameter('imgsz', 640)
        self.declare_parameter('conf', 0.25)
        self.declare_parameter('device', '0')  # GPU: '0', CPU: 'cpu'

        # 預設關掉 annotated image，避免 WSL 又傳 raw image 回 Pi
        self.declare_parameter('publish_annotated', False)
        self.declare_parameter('annotated_every_n', 3)

        model_name = self.get_parameter('model_name').value
        image_topic = self.get_parameter('image_topic').value
        detection_topic = self.get_parameter('detection_topic').value
        annotated_topic = self.get_parameter('annotated_topic').value

        self.imgsz = int(self.get_parameter('imgsz').value)
        self.conf = float(self.get_parameter('conf').value)
        self.device = self.get_parameter('device').value
        self.publish_annotated = bool(self.get_parameter('publish_annotated').value)
        self.annotated_every_n = int(self.get_parameter('annotated_every_n').value)

        if self.annotated_every_n <= 0:
            self.annotated_every_n = 1

        # =========================
        # Load YOLO model
        # =========================
        package_share_dir = get_package_share_directory('balloon_yolo')
        model_path = os.path.join(
            package_share_dir,
            'models',
            model_name
        )

        if not os.path.exists(model_path):
            raise FileNotFoundError(f'Model not found: {model_path}')

        self.get_logger().info(f'Loading YOLO model: {model_path}')
        self.model = YOLO(model_path)

        self.bridge = CvBridge()

        # =========================
        # QoS
        # =========================
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE
        )

        self.detection_pub = self.create_publisher(
            String,
            detection_topic,
            10
        )

        # 如果 publish_annotated=True，這個 topic 仍然是 raw Image
        # 測速度時建議保持 False
        self.annotated_pub = self.create_publisher(
            Image,
            annotated_topic,
            image_qos
        )

        # 訂閱 JPEG 壓縮影像
        self.image_sub = self.create_subscription(
            CompressedImage,
            image_topic,
            self.image_callback,
            image_qos
        )

        self.inference_count = 0
        self.last_log_time = time.time()

        self.get_logger().info(f'Subscribed to compressed image: {image_topic}')
        self.get_logger().info(f'Publishing detection to: {detection_topic}')
        self.get_logger().info(f'Publishing annotated image to: {annotated_topic}')
        self.get_logger().info(
            f'YOLO params: imgsz={self.imgsz}, conf={self.conf}, device={self.device}, '
            f'publish_annotated={self.publish_annotated}, annotated_every_n={self.annotated_every_n}'
        )
        self.get_logger().info('Image QoS: BEST_EFFORT, KEEP_LAST, depth=1')

    def image_callback(self, msg: CompressedImage):
        callback_start = time.time()

        # =========================
        # Decode JPEG to OpenCV frame
        # =========================
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        except Exception as e:
            self.get_logger().error(f'Failed to decode JPEG image: {e}')
            return

        if frame is None:
            self.get_logger().error('Decoded frame is None')
            return

        frame_h, frame_w = frame.shape[:2]

        # =========================
        # YOLO inference
        # =========================
        try:
            results = self.model(
                frame,
                imgsz=self.imgsz,
                conf=self.conf,
                device=self.device,
                verbose=False
            )
        except Exception as e:
            self.get_logger().error(f'YOLO inference failed: {e}')
            return

        inference_end = time.time()
        inference_ms = (inference_end - callback_start) * 1000.0

        result = results[0]

        # 原始 frame timestamp
        frame_time = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

        detection_data = {
            'detected': False,
            'class_id': -1,
            'class_name': '',
            'confidence': 0.0,
            'center_x': -1.0,
            'center_y': -1.0,
            'box_width': 0.0,
            'box_height': 0.0,
            'box_area': 0.0,
            'frame_width': frame_w,
            'frame_height': frame_h,
            'frame_time': frame_time,
            'inference_ms': inference_ms
        }

        # 如果有多顆氣球，選最大 bounding box
        if result.boxes is not None and len(result.boxes) > 0:
            best = None
            best_area = -1.0

            for box in result.boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                confidence = float(box.conf[0].item())
                class_id = int(box.cls[0].item())

                box_width = x2 - x1
                box_height = y2 - y1
                box_area = box_width * box_height

                if box_area > best_area:
                    best_area = box_area
                    best = {
                        'x1': x1,
                        'y1': y1,
                        'x2': x2,
                        'y2': y2,
                        'confidence': confidence,
                        'class_id': class_id,
                        'box_width': box_width,
                        'box_height': box_height,
                        'box_area': box_area
                    }

            if best is not None:
                center_x = (best['x1'] + best['x2']) / 2.0
                center_y = (best['y1'] + best['y2']) / 2.0
                class_name = self.model.names.get(best['class_id'], str(best['class_id']))

                detection_data = {
                    'detected': True,
                    'class_id': best['class_id'],
                    'class_name': class_name,
                    'confidence': best['confidence'],
                    'center_x': center_x,
                    'center_y': center_y,
                    'box_width': best['box_width'],
                    'box_height': best['box_height'],
                    'box_area': best['box_area'],
                    'frame_width': frame_w,
                    'frame_height': frame_h,
                    'frame_time': frame_time,
                    'inference_ms': inference_ms
                }

        # =========================
        # Publish detection JSON
        # =========================
        detection_msg = String()
        detection_msg.data = json.dumps(detection_data)
        self.detection_pub.publish(detection_msg)

        self.inference_count += 1

        # 每 2 秒印一次速度資訊
        now = time.time()
        if now - self.last_log_time >= 2.0:
            self.get_logger().info(
                f'YOLO inference_ms={inference_ms:.1f}, '
                f'detected={detection_data["detected"]}, '
                f'conf={detection_data["confidence"]:.3f}, '
                f'center=({detection_data["center_x"]:.1f}, {detection_data["center_y"]:.1f}), '
                f'frame={frame_w}x{frame_h}'
            )
            self.last_log_time = now

        # =========================
        # Optional annotated image
        # =========================
        if self.publish_annotated and (self.inference_count % self.annotated_every_n == 0):
            try:
                annotated_frame = result.plot()
                annotated_msg = self.bridge.cv2_to_imgmsg(
                    annotated_frame,
                    encoding='bgr8'
                )
                annotated_msg.header = msg.header
                self.annotated_pub.publish(annotated_msg)
            except Exception as e:
                self.get_logger().warn(f'Failed to publish annotated image: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = BalloonYoloNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
