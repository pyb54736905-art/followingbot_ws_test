import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import serial


class SerialCmdBridge(Node):
    def __init__(self):
        super().__init__('serial_cmd_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baud').get_parameter_value().integer_value

        self.target_speed = 0.0
        self.target_steer = 0.0

        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Serial opened: {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'Failed to open serial port: {e}')
            self.ser = None

        self.sub_speed = self.create_subscription(
            Float64,
            '/target_speed',
            self.speed_callback,
            10
        )

        self.sub_steer = self.create_subscription(
            Float64,
            '/target_steer',
            self.steer_callback,
            10
        )

        self.timer = self.create_timer(0.05, self.send_command)

    def speed_callback(self, msg):
        self.target_speed = msg.data

    def steer_callback(self, msg):
        self.target_steer = msg.data

    def send_command(self):
        if self.ser is None:
            return

        cmd = f'CMD,{self.target_speed:.3f},{self.target_steer:.3f}\n'
        try:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f'Sent: {cmd.strip()}')
        except Exception as e:
            self.get_logger().warn(f'Serial write error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SerialCmdBridge()
    rclpy.spin(node)

    if node.ser is not None:
        node.ser.close()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
