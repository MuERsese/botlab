"""Record /cmd_vel, /odom and /gyrodom to a CSV file for the Checkpoint 1 plots.

Usage (on the robot, while step_cmd_test.py or the motion controller is running):
    python3 log_motion_data.py step_ff.csv
Stop with Ctrl+C. Then plot on any machine:
    python3 plot_motion_data.py step_ff.csv
"""
import csv
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MotionLogger(Node):
    def __init__(self, path):
        super().__init__('motion_logger')
        self.file = open(path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['t', 'topic', 'x', 'y', 'theta', 'vx', 'wz'])
        self.t0 = time.time()
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/odom', lambda m: self.on_odom('odom', m), 10)
        self.create_subscription(Odometry, '/gyrodom', lambda m: self.on_odom('gyrodom', m),
                                 qos_profile_sensor_data)
        self.get_logger().info(f'Logging to {path}')

    def now(self):
        return time.time() - self.t0

    def on_cmd(self, msg):
        self.writer.writerow([f'{self.now():.4f}', 'cmd_vel', '', '', '',
                              msg.linear.x, msg.angular.z])

    def on_odom(self, name, msg):
        p = msg.pose.pose
        self.writer.writerow([f'{self.now():.4f}', name, p.position.x, p.position.y,
                              yaw_from_quat(p.orientation),
                              msg.twist.twist.linear.x, msg.twist.twist.angular.z])

    def close(self):
        self.file.close()


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'motion_log.csv'
    rclpy.init()
    node = MotionLogger(path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
