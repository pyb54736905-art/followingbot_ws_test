import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import serial


class SerialStateBridge(Node):
    def __init__(self):
        super().__init__('serial_state_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        self.ser = serial.Serial(port, baud, timeout=0.1)

        # 🔥 STEP 1-12 핵심: 퍼블리셔 생성
        self.pub_cmd_v = self.create_publisher(Float64, '/cmd_speed_fb', 10)
        self.pub_cmd_s = self.create_publisher(Float64, '/cmd_steer_fb', 10)
        self.pub_lrpm = self.create_publisher(Float64, '/left_rpm', 10)
        self.pub_rrpm = self.create_publisher(Float64, '/right_rpm', 10)
        self.pub_speed = self.create_publisher(Float64, '/measured_speed', 10)

        self.timer = self.create_timer(0.02, self.read_serial)

        self.get_logger().info(f'serial_state_bridge started: {port}, {baud}')

    # 🔥 STATE 파싱 함수
    def parse_state_line(self, line: str):
        data = {}

        parts = line.split(',')

        for item in parts[1:]:
            if '=' in item:
                k, v = item.split('=', 1)
                data[k] = v

        return data

    def read_serial(self):
        try:
            if self.ser.in_waiting > 0:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()

                if not line:
                    return

                # STATE만 처리
                if line.startswith('STATE,'):

                    parsed = self.parse_state_line(line)

                    # 🔥 값 추출
                    cmd_v = float(parsed.get('cmd_v', 0.0))
                    cmd_s = float(parsed.get('cmd_s', 0.0))
                    lrpm = float(parsed.get('lrpm', 0.0))
                    rrpm = float(parsed.get('rrpm', 0.0))
                    meas_v = float(parsed.get('meas_v', 0.0))

                    # 🔥 토픽 publish
                    self.pub_cmd_v.publish(Float64(data=cmd_v))
                    self.pub_cmd_s.publish(Float64(data=cmd_s))
                    self.pub_lrpm.publish(Float64(data=lrpm))
                    self.pub_rrpm.publish(Float64(data=rrpm))
                    self.pub_speed.publish(Float64(data=meas_v))

                    # 디버그 로그
                    self.get_logger().info(
                        f'v={cmd_v:.2f}, steer={cmd_s:.2f}, speed={meas_v:.2f}'
                    )

        except Exception as e:
            self.get_logger().error(f'serial error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SerialStateBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
