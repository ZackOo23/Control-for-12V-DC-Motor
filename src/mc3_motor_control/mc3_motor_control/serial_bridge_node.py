import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16, Float32
import serial
from rclpy.qos import qos_profile_sensor_data


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)

        port = str(self.get_parameter('port').value)
        baud = int(self.get_parameter('baud').value)

        self.ser = serial.Serial(port, baud, timeout=0.01)
        self.get_logger().info(f'Connected to {port} @ {baud}')

        self.sub_pwm = self.create_subscription(Int16, '/pwm_cmd', self.cb_pwm, 10)
        self.pub_meas = self.create_publisher(Float32, '/w_meas', 10)

        self.timer = self.create_timer(0.02, self.read_loop)  # 50 Hz

    def cb_pwm(self, msg: Int16):
        pwm = int(msg.data)
        pwm = max(-255, min(255, pwm))
        try:
            self.ser.write(f'{pwm}\n'.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f'Serial write error: {e}')

    def read_loop(self):
        try:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                return

            # acepta "RPM:123.4" o "123.4"
            if line.startswith('RPM:'):
                line = line.split(':', 1)[1]

            rpm = float(line)
            msg = Float32()
            msg.data = rpm
            self.pub_meas.publish(msg)

        except ValueError:
            return
        except Exception as e:
            self.get_logger().error(f'Serial read error: {e}')

def main():
    rclpy.init()
    node = SerialBridgeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
