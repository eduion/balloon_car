import json
import serial
import rclpy

from rclpy.node import Node
from std_msgs.msg import String, Float32


class ArduinoBridgeNode(Node):
    def __init__(self):
        super().__init__('arduino_bridge_node')

        # =========================
        # Parameters
        # =========================
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('max_duration_ms', 600)

        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)

        # =========================
        # Serial
        # =========================
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.01
            )
            self.get_logger().info(
                f'Connected to Arduino: {self.port}, baudrate={self.baudrate}'
            )
        except Exception as e:
            self.ser = None
            self.get_logger().error(f'Failed to open serial port {self.port}: {e}')

        # =========================
        # Publisher: HC-SR04 distance
        # =========================
        self.distance_pub = self.create_publisher(
            Float32,
            '/ultrasonic_distance',
            10
        )

        # =========================
        # Subscriber: command from decision_node
        # =========================
        self.cmd_sub = self.create_subscription(
            String,
            '/cmd_car',
            self.cmd_callback,
            10
        )

        # =========================
        # Timer: read serial
        # =========================
        self.read_timer = self.create_timer(0.02, self.read_serial)

        # action → Arduino command char
        self.action_to_char = {
            'SEARCH': 'A',
            'LEFT': 'L',
            'RIGHT': 'R',
            'FORWARD': 'F',
            'STOP': 'S',
            'POP': 'P',
        }

    # ============================================================
    # /cmd_car callback
    # ============================================================
    def cmd_callback(self, msg: String):
        """
        Input:
        /cmd_car std_msgs/String

        Example:
        {
          "action": "FORWARD",
          "speed": 0.25,
          "duration_ms": 400
        }

        Output to Arduino:
        F:400
        """

        if self.ser is None:
            self.get_logger().warn('Serial is not connected.')
            return

        max_duration_ms = int(self.get_parameter('max_duration_ms').value)

        try:
            data = json.loads(msg.data)

            action = str(data.get('action', 'STOP')).upper()
            duration_ms = int(data.get('duration_ms', 0))

        except Exception as e:
            self.get_logger().warn(f'Invalid /cmd_car JSON: {msg.data}, error={e}')
            action = 'STOP'
            duration_ms = 0

        if action not in self.action_to_char:
            self.get_logger().warn(f'Unknown action: {action}, use STOP instead.')
            action = 'STOP'
            duration_ms = 0

        # STOP 一律 duration 0
        if action == 'STOP':
            duration_ms = 0

        # 安全限制，避免 duration 太大
        if duration_ms < 0:
            duration_ms = 0

        if duration_ms > max_duration_ms:
            self.get_logger().warn(
                f'duration_ms too large: {duration_ms}, limit to {max_duration_ms}'
            )
            duration_ms = max_duration_ms

        cmd_char = self.action_to_char[action]

        # 傳給 Arduino 的格式：F:400\n
        serial_cmd = f'{cmd_char}:{duration_ms}\n'

        try:
            self.ser.write(serial_cmd.encode('utf-8'))
            self.get_logger().info(
                f'Send to Arduino: action={action}, serial="{serial_cmd.strip()}"'
            )
        except Exception as e:
            self.get_logger().error(f'Failed to write serial: {e}')

    # ============================================================
    # Read Arduino serial
    # ============================================================
    def read_serial(self):
        """
        Arduino output:
        D:35.2

        Publish:
        /ultrasonic_distance std_msgs/Float32
        """

        if self.ser is None:
            return

        try:
            while self.ser.in_waiting > 0:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()

                if not line:
                    continue

                if line.startswith('D:'):
                    value_str = line[2:]

                    try:
                        distance = float(value_str)

                        msg = Float32()
                        msg.data = distance
                        self.distance_pub.publish(msg)

                        self.get_logger().debug(
                            f'Publish /ultrasonic_distance: {distance:.2f} cm'
                        )

                    except ValueError:
                        self.get_logger().warn(f'Invalid distance line: {line}')

                else:
                    # 例如 Arduino Ready，先忽略
                    self.get_logger().debug(f'Ignore serial line: {line}')

        except Exception as e:
            self.get_logger().error(f'Failed to read serial: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridgeNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        # 結束前送 STOP
        try:
            if node.ser is not None:
                node.ser.write(b'S:0\n')
                node.ser.close()
        except Exception:
            pass

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
