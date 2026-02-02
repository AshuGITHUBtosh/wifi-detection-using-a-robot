#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time
from tf_transformations import euler_from_quaternion


class SimpleTurnPIDController(Node):
    def __init__(self):
        super().__init__('simple_turn_pid_controller')

        # ROS interfaces
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.timer = self.create_timer(0.02, self.control_loop)  # 50 Hz

        # Target
        self.target_angle = math.pi / 2  # 90 degrees

        # PID gains (tuned)
        self.Kp = 1.8
        self.Ki = 0.0
        self.Kd = 0.25

        # Limits
        self.max_angular_speed = 0.4
        self.min_angular_speed = 0.05
        self.angle_tolerance = math.radians(1.0)  # stop within 1°

        # State machine
        self.state = "TURN_INIT"
        self.turn_count = 0

        # Odometry
        self.yaw = 0.0
        self.start_yaw = 0.0

        # PID variables
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = time.time()

        # Logging
        self.initial_yaw_logged = False
        self.file = open("odom_yaw_log.txt", "w")

        self.get_logger().info("PID 90-degree turn controller started")

    # ---------------- ODOM CALLBACK ----------------
    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

    # ---------------- CONTROL LOOP ----------------
    def control_loop(self):
        twist = Twist()
        now = time.time()
        dt = now - self.prev_time
        self.prev_time = now

        # Log initial yaw once
        if not self.initial_yaw_logged:
            yaw_deg = math.degrees(self.yaw)
            self.file.write(f"Initial yaw: {yaw_deg:.2f} degrees\n")
            self.file.flush()
            self.initial_yaw_logged = True

        # -------- TURN INIT --------
        if self.state == "TURN_INIT":
            self.start_yaw = self.yaw
            self.prev_error = self.target_angle
            self.integral = 0.0
            self.state = "TURNING"
            self.get_logger().info(f"Turn {self.turn_count + 1} started")

        # -------- TURNING (PID) --------
        elif self.state == "TURNING":
            delta = self.normalize_angle(self.yaw - self.start_yaw)
            angle_turned = abs(delta)

            error = self.target_angle - angle_turned
            self.integral += error * dt
            derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
            self.prev_error = error

            omega = (
                self.Kp * error +
                self.Ki * self.integral +
                self.Kd * derivative
            )

            # Clamp speed
            omega = max(min(omega, self.max_angular_speed), -self.max_angular_speed)

            # Ensure minimum speed (avoid stall)
            if abs(omega) < self.min_angular_speed:
                omega = math.copysign(self.min_angular_speed, omega)

            twist.angular.z = omega

            # Stop condition
            if abs(error) <= self.angle_tolerance:
                self.stop_robot()
                self.save_odom(angle_turned)
                self.turn_count += 1
                self.wait_start_time = time.time()
                self.state = "WAIT"

        # -------- WAIT --------
        elif self.state == "WAIT":
            if time.time() - self.wait_start_time >= 1.0:
                if self.turn_count < 2:
                    self.state = "TURN_INIT"
                else:
                    self.get_logger().info("Completed two accurate 90° turns")
                    self.file.close()
                    rclpy.shutdown()
                    return

        self.cmd_pub.publish(twist)

    # ---------------- HELPERS ----------------
    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def save_odom(self, angle_turned):
        angle_deg = math.degrees(angle_turned)
        yaw_deg = math.degrees(self.yaw)
        line = (
            f"Turn {self.turn_count + 1}: "
            f"Δyaw = {angle_deg:.2f}°, final yaw = {yaw_deg:.2f}°\n"
        )
        self.file.write(line)
        self.file.flush()
        self.get_logger().info(line.strip())

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleTurnPIDController()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == '__main__':
    main()
