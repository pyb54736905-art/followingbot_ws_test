import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        # ---------------------------
        # Parameters
        # ---------------------------
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('cmd_period', 0.05)     # 20 Hz
        self.declare_parameter('read_period', 0.02)    # 50 Hz
        self.declare_parameter('open_delay', 2.0)      # Arduino reset 대기
        self.declare_parameter('verbose_tx', True)
        self.declare_parameter('verbose_rx', False)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.cmd_period = self.get_parameter('cmd_period').value
        self.read_period = self.get_parameter('read_period').value
        self.open_delay = self.get_parameter('open_delay').value
        self.verbose_tx = self.get_parameter('verbose_tx').value
        self.verbose_rx = self.get_parameter('verbose_rx').value

        # ---------------------------
        # Internal states
        # ---------------------------
        self.target_speed = 0.0
        self.target_steer = 0.0
        self.last_cmd_string = ''
        self.ser = None

        # ---------------------------
        # Publishers
        # ---------------------------
        self.pub_cmd_v = self.create_publisher(Float64, '/cmd_speed_fb', 10)
        self.pub_cmd_s = self.create_publisher(Float64, '/cmd_steer_fb', 10)
        self.pub_lrpm = self.create_publisher(Float64, '/left_rpm', 10)
        self.pub_rrpm = self.create_publisher(Float64, '/right_rpm', 10)
        self.pub_speed = self.create_publisher(Float64, '/measured_speed', 10)

        # ---------------------------
        # Subscribers
        # ---------------------------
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

        # ---------------------------
        # Serial open
        # ---------------------------
        self.open_serial()

        # ---------------------------
        # Timers
        # ---------------------------
        self.tx_timer = self.create_timer(self.cmd_period, self.send_command)
        self.rx_timer = self.create_timer(self.read_period, self.read_serial)

        self.get_logger().info('serial_bridge started')

    def open_serial(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.01)
            self.get_logger().info(f'Serial opened: {self.port} @ {self.baud}')

            # Arduino Due USB CDC 연결 시 포트 open 직후 리셋될 수 있으므로 대기
            import time
            time.sleep(float(self.open_delay))

            # 초기 버퍼 정리
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()

            self.get_logger().info('Serial buffers flushed, ready')
        except Exception as e:
            self.get_logger().error(f'Failed to open serial port: {e}')
            self.ser = None

    def speed_callback(self, msg: Float64):
        self.target_speed = float(msg.data)

    def steer_callback(self, msg: Float64):
        self.target_steer = float(msg.data)

    def send_command(self):
        if self.ser is None:
            return

        cmd = f'CMD,{self.target_speed:.3f},{self.target_steer:.3f}\n'

        try:
            self.ser.write(cmd.encode('utf-8'))
            self.last_cmd_string = cmd.strip()

            if self.verbose_tx:
                self.get_logger().info(
                    f'TX -> {self.last_cmd_string}'
                )
        except Exception as e:
            self.get_logger().error(f'Serial write error: {e}')

    def parse_state_line(self, line: str):
        data = {}
        parts = line.split(',')

        for item in parts[1:]:
            if '=' in item:
                k, v = item.split('=', 1)
                data[k.strip()] = v.strip()

        return data

    def read_serial(self):
        if self.ser is None:
            return

        try:
            while self.ser.in_waiting > 0:
                raw = self.ser.readline()
                line = raw.decode('utf-8', errors='ignore').strip()

                if not line:
                    continue

                # Arduino debug line
                if line.startswith('RX_CMD') or line.startswith('SET_RPM') or line.startswith('BOOT'):
                    self.get_logger().info(f'ARDUINO -> {line}')
                    continue

                # STATE line
                if line.startswith('STATE,'):
                    parsed = self.parse_state_line(line)

                    cmd_v = float(parsed.get('cmd_v', 0.0))
                    cmd_s = float(parsed.get('cmd_s', 0.0))
                    lrpm = float(parsed.get('lrpm', 0.0))
                    rrpm = float(parsed.get('rrpm', 0.0))
                    meas_v = float(parsed.get('meas_v', 0.0))

                    self.pub_cmd_v.publish(Float64(data=cmd_v))
                    self.pub_cmd_s.publish(Float64(data=cmd_s))
                    self.pub_lrpm.publish(Float64(data=lrpm))
                    self.pub_rrpm.publish(Float64(data=rrpm))
                    self.pub_speed.publish(Float64(data=meas_v))

                    if self.verbose_rx:
                        self.get_logger().info(
                            f'RX STATE -> cmd_v={cmd_v:.3f}, cmd_s={cmd_s:.3f}, '
                            f'lrpm={lrpm:.1f}, rrpm={rrpm:.1f}, meas_v={meas_v:.3f}'
                        )
                    continue

                # 그 외 Arduino 텍스트 로그
                self.get_logger().info(f'ARDUINO -> {line}')

        except Exception as e:
            self.get_logger().error(f'Serial read error: {e}')

    def destroy_node(self):
        if self.ser is not None:
            try:
                self.ser.close()
                self.get_logger().info('Serial closed')
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
