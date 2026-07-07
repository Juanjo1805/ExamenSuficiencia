#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Joy

class TTCControl(Node):
    def __init__(self):
        super().__init__('ttc_control')

        # -------- PARÁMETROS ROS (leídos desde launch) --------
        self.declare_parameter('ttc_min',              0.6)
        self.declare_parameter('v_max',                1.6)
        self.declare_parameter('v_min',                0.15)   # velocidad mínima garantizada
        self.declare_parameter('kp_steering',          1.2)
        self.declare_parameter('max_steering',         2.5)
        self.declare_parameter('steering_slowdown',    1.5)
        self.declare_parameter('angle_deadband',       0.05)
        self.declare_parameter('ttc_slowdown_gain',    2.0)
        self.declare_parameter('max_steering_step',    0.18)
        self.declare_parameter('velocity_alpha',       0.35)

        self.ttc_ref        = self.get_parameter('ttc_min').value
        self.v_max          = self.get_parameter('v_max').value
        self.v_min          = self.get_parameter('v_min').value
        self.kp             = self.get_parameter('kp_steering').value
        self.max_steering   = self.get_parameter('max_steering').value
        self.slow_gain      = self.get_parameter('steering_slowdown').value
        self.deadband       = self.get_parameter('angle_deadband').value
        self.ttc_slow_gain  = self.get_parameter('ttc_slowdown_gain').value
        self.max_steer_step = abs(float(self.get_parameter('max_steering_step').value))
        self.velocity_alpha = max(0.0, min(1.0, float(self.get_parameter('velocity_alpha').value)))
        self.rb_pressed = False  # Estado del botón RB del joystick

        # -------- ESTADO --------
        self.gap_angle = 0.0
        self.min_ttc   = float('inf')
        self.prev_steering = 0.0
        self.prev_velocity = 0.0

        # -------- SUBS --------
        self.create_subscription(Float32, '/gap_angle', self.gap_callback, 10)
        self.create_subscription(Float32, '/min_ttc',   self.ttc_callback, 10)
        self.joy_sub = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

        # -------- PUB --------
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel_ctrl', 10)

        # -------- TIMER 20 Hz --------
        self.create_timer(0.02, self.compute_and_publish)

        self.get_logger().info(
            f"TTCControl OK | v_max={self.v_max} v_min={self.v_min} "
            f"kp={self.kp} ttc_ref={self.ttc_ref}"
        )

    # -------------------------------------------------------
    def gap_callback(self, msg: Float32):
        self.gap_angle = msg.data

    def ttc_callback(self, msg: Float32):
        self.min_ttc = msg.data

    def joy_callback(self, msg):
        # Handle joystick messages if needed
        self.rb_pressed = len(msg.buttons) > 5 and msg.buttons[5] == 1


    # -------------------------------------------------------
    def compute_and_publish(self):

        # -------- STEERING --------
        angle = self.gap_angle if abs(self.gap_angle) >= self.deadband else 0.0

        steering = self.kp * angle
        steering = steering / (1.0 + abs(steering))*self.max_steering                    # suavizado no lineal → (-1, 1)
        steering = max(-self.max_steering, min(self.max_steering, steering))
        steer_step = steering - self.prev_steering
        if abs(steer_step) > self.max_steer_step:
            steering = self.prev_steering + self.max_steer_step * (1.0 if steer_step > 0.0 else -1.0)

        # if steering > 0.1 and steering < 1.1:
        #     steering = 1.1
        # elif steering < -0.1 and steering > -1.1:
        #     steering = -1.1


        base_vel = self.v_max

        # -------- ACOPLAMIENTO GIRO–VELOCIDAD --------
        velocity = base_vel / (1.0 + self.slow_gain * abs(steering))

        # -------- ACOPLAMIENTO TTC–VELOCIDAD --------
        # Si el frente se esta cerrando, el follow-gap debe reducir antes de que
        # AEB tenga que frenar en reversa.
        ttc_limited = self.min_ttc != float('inf') and self.min_ttc < self.ttc_ref * self.ttc_slow_gain
        if ttc_limited:
            ttc_scale = max(0.0, self.min_ttc / (self.ttc_ref * self.ttc_slow_gain))
            velocity *= ttc_scale

        # -------- SATURACIÓN DE VELOCIDAD --------
        # Colisión gestionada por AEB; aquí se limita el comando al rango útil.
        min_velocity = 0.0 if ttc_limited else self.v_min
        velocity = max(min_velocity, min(self.v_max, velocity))
        velocity = (
            (1.0 - self.velocity_alpha) * self.prev_velocity
            + self.velocity_alpha * velocity
        )

        # -------- PUBLICAR --------
        cmd = TwistStamped()
        cmd.header.stamp    = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        if(not self.rb_pressed):
                velocity = 0.0
                steering = 0.0
                self.get_logger().info("Dead man activado", throttle_duration_sec=2.0)
        cmd.twist.linear.x  = float(velocity)
        cmd.twist.angular.z = float(steering)
        self.cmd_pub.publish(cmd)
        self.prev_velocity = float(velocity)
        self.prev_steering = float(steering)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(TTCControl())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
