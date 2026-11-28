import threading
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

import cv2
from flask import Flask, Response


class WebVideoNode(Node):
    def __init__(self):
        super().__init__('web_video_node')

        self.declare_parameter('image_topic', '/yolo/image_annotated')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 5000)
        self.declare_parameter('jpeg_quality', 80)

        self.image_topic = self.get_parameter('image_topic').value
        self.host = self.get_parameter('host').value
        self.port = int(self.get_parameter('port').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self.jpeg_quality = max(1, min(100, self.jpeg_quality))

        self.bridge = CvBridge()

        self.latest_frame = None
        self.frame_lock = threading.Lock()

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE
        )

        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            image_qos
        )

        self.app = Flask(__name__)
        self.setup_routes()

        self.get_logger().info(f'Web video node subscribed to: {self.image_topic}')
        self.get_logger().info(f'Open browser: http://localhost:{self.port}')
        self.get_logger().info(f'Flask server host={self.host}, port={self.port}')

        self.flask_thread = threading.Thread(target=self.run_flask, daemon=True)
        self.flask_thread.start()

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'Failed to convert image: {e}')
            return

        with self.frame_lock:
            self.latest_frame = frame

    def setup_routes(self):
        @self.app.route('/')
        def index():
            return """
            <html>
            <head>
                <title>Balloon YOLO Stream</title>
                <style>
                    body {
                        background: #111;
                        color: white;
                        font-family: Arial, sans-serif;
                        text-align: center;
                    }
                    img {
                        max-width: 95vw;
                        max-height: 85vh;
                        border: 2px solid #555;
                    }
                </style>
            </head>
            <body>
                <h2>Balloon YOLO Annotated Stream</h2>
                <p>Topic: /yolo/image_annotated</p>
                <img src="/video_feed">
            </body>
            </html>
            """

        @self.app.route('/video_feed')
        def video_feed():
            return Response(
                self.generate_frames(),
                mimetype='multipart/x-mixed-replace; boundary=frame'
            )

    def generate_frames(self):
        while True:
            with self.frame_lock:
                if self.latest_frame is None:
                    frame = None
                else:
                    frame = self.latest_frame.copy()

            if frame is None:
                time.sleep(0.05)
                continue

            encode_params = [
                int(cv2.IMWRITE_JPEG_QUALITY),
                self.jpeg_quality
            ]

            success, buffer = cv2.imencode('.jpg', frame, encode_params)

            if not success:
                time.sleep(0.05)
                continue

            jpg_bytes = buffer.tobytes()

            yield (
                b'--frame\r\n'
                b'Content-Type: image/jpeg\r\n\r\n' + jpg_bytes + b'\r\n'
            )

            time.sleep(0.03)

    def run_flask(self):
        self.app.run(
            host=self.host,
            port=self.port,
            debug=False,
            threaded=True,
            use_reloader=False
        )


def main(args=None):
    rclpy.init(args=args)

    node = WebVideoNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

