#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32, Int16
from rclpy.qos import qos_profile_sensor_data


class PIDNode(Node):
    def __init__(self):
        super().__init__('pid_node')

        # ---------- Params ----------
        self.declare_parameter('kp', 1.0)
        self.declare_parameter('ki', 0.6)
        self.declare_parameter('kd', 0.02)

        self.declare_parameter('u_min', -255.0)
        self.declare_parameter('u_max', 255.0)

        self.declare_parameter('i_min', -200.0)
        self.declare_parameter('i_max', 200.0)

        self.declare_parameter('d_filter_alpha', 0.2)   # filtro derivativo
        self.declare_parameter('meas_filter_alpha', 0.15)  # filtro de medición

        # ---------- Topics ----------
        self.w_ref = 0.0
        self.w_meas = 0.0
        self.have_ref = False
        self.have_meas = False

        self.sub_ref = self.create_subscription(
            Float32, '/w_ref', self._ref_cb, qos_profile_sensor_data
        )
        self.sub_meas = self.create_subscription(
            Float32, '/w_meas', self._meas_cb, qos_profile_sensor_data
        )
        self.pub_pwm = self.create_publisher(Int16, '/pwm_cmd', 10)

        # ---------- PID state ----------
        self.e_prev = 0.0
        self.i_term = 0.0
        self.d_filt = 0.0

        self.last_time = self.get_clock().now()
        self.last_log_time = self.get_clock().now()

        self.timer = self.create_timer(0.02, self._control_step)

        self.get_logger().info("PIDNode listo. Esperando /w_ref y /w_meas ...")

    def _ref_cb(self, msg: Float32):
        self.w_ref = float(msg.data)
        self.have_ref = True

    def _meas_cb(self, msg: Float32):
        raw = float(msg.data)
        alpha_m = float(self.get_parameter('meas_filter_alpha').value)
        alpha_m = max(0.0, min(1.0, alpha_m))

        # Filtro exponencial simple
        if not self.have_meas:
            self.w_meas = raw
        else:
            self.w_meas = (1.0 - alpha_m) * self.w_meas + alpha_m * raw

        self.have_meas = True

    def _control_step(self):
        if not (self.have_ref and self.have_meas):
            return

        # dt
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            dt = 0.02

        # Params
        kp = float(self.get_parameter('kp').value)
        ki = float(self.get_parameter('ki').value)
        kd = float(self.get_parameter('kd').value)

        u_min = float(self.get_parameter('u_min').value)
        u_max = float(self.get_parameter('u_max').value)

        i_min = float(self.get_parameter('i_min').value)
        i_max = float(self.get_parameter('i_max').value)

        alpha_d = float(self.get_parameter('d_filter_alpha').value)
        alpha_d = max(0.0, min(1.0, alpha_d))

        # Reset del PID cerca de cero
        if abs(self.w_ref) < 1.0:
            self.i_term = 0.0
            self.e_prev = 0.0
            self.d_filt = 0.0

        # Banda muerta cerca de cero
        if abs(self.w_ref) < 1.0 and abs(self.w_meas) < 5.0:
            msg = Int16()
            msg.data = 0
            self.pub_pwm.publish(msg)
            return

        # Error
        e = self.w_ref - self.w_meas

        # Integral con clamp
        self.i_term += e * dt
        if self.i_term > i_max:
            self.i_term = i_max
        elif self.i_term < i_min:
            self.i_term = i_min

        # Derivada filtrada
        de = (e - self.e_prev) / dt
        self.d_filt = (1.0 - alpha_d) * self.d_filt + alpha_d * de
        self.e_prev = e

        # PID
        u = kp * e + ki * self.i_term + kd * self.d_filt

        # Saturación
        if u > u_max:
            u = u_max
        elif u < u_min:
            u = u_min

        # Publica PWM
        msg = Int16()
        msg.data = int(round(u))
        self.pub_pwm.publish(msg)

        # Log cada ~0.25 s para no spamear
        log_dt = (now - self.last_log_time).nanoseconds * 1e-9
        if log_dt >= 0.25:
            self.last_log_time = now
            self.get_logger().info(
                f"ref={self.w_ref:.2f}, meas={self.w_meas:.2f}, e={e:.2f}, u={u:.2f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = PIDNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
