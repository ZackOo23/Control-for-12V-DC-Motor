#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class SetpointNode(Node):
    def __init__(self):
        super().__init__('setpoint_node')
        self.pub = self.create_publisher(Float32, '/w_ref', 10)

        # mode: 'step', 'sine', 'square'
        self.declare_parameter('mode', 'step')

        # velocidad máxima en RPM para mapear -1..1
        self.declare_parameter('max_speed', 100.0)

        # STEP en rango normalizado [-1, 1]
        self.declare_parameter('step_value', 0.0)

        # SINE en rango normalizado
        self.declare_parameter('sine_amp', 0.5)       # por ejemplo 0.5
        self.declare_parameter('sine_bias', 0.0)      # centro
        self.declare_parameter('sine_freq_hz', 0.05)

        # SQUARE en rango normalizado
        self.declare_parameter('square_amp', 0.5)
        self.declare_parameter('square_bias', 0.0)
        self.declare_parameter('square_freq_hz', 0.05)

        self.declare_parameter('rate_hz', 50.0)

        self.t = 0.0
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.dt = 1.0 / self.rate_hz
        self.timer = self.create_timer(self.dt, self.loop)

    def clamp_norm(self, x: float) -> float:
        return max(-1.0, min(1.0, x))

    def loop(self):
        mode = str(self.get_parameter('mode').value)
        max_speed = float(self.get_parameter('max_speed').value)

        ref_norm = 0.0

        if mode == 'sine':
            amp = float(self.get_parameter('sine_amp').value)
            bias = float(self.get_parameter('sine_bias').value)
            f = float(self.get_parameter('sine_freq_hz').value)

            ref_norm = bias + amp * math.sin(2.0 * math.pi * f * self.t)
            ref_norm = self.clamp_norm(ref_norm)

        elif mode == 'square':
            amp = float(self.get_parameter('square_amp').value)
            bias = float(self.get_parameter('square_bias').value)
            f = float(self.get_parameter('square_freq_hz').value)

            if math.sin(2.0 * math.pi * f * self.t) >= 0.0:
                ref_norm = bias + amp
            else:
                ref_norm = bias - amp

            ref_norm = self.clamp_norm(ref_norm)

        else:
            ref_norm = float(self.get_parameter('step_value').value)
            ref_norm = self.clamp_norm(ref_norm)

        msg = Float32()
        msg.data = ref_norm * max_speed   # mapeo de -1..1 a -100..100 RPM
        self.pub.publish(msg)

        self.t += self.dt


def main():
    rclpy.init()
    node = SetpointNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
