import csv
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

OUTPUT_PATH = '/sim_ws/src/slam_config/recorded_lap_raw.csv'


class LapRecorderNode(Node):
    def __init__(self):
        super().__init__('lap_recorder_node')
        self.rows = []
        self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.get_logger().info('Lap recorder ready, listening on /ego_racecar/odom')

    def odom_callback(self, msg: Odometry):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        yaw = 2.0 * math.atan2(qz, qw)
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed = math.hypot(vx, vy)
        self.rows.append((t, x, y, yaw, speed))

    def save(self):
        if not self.rows:
            self.get_logger().warn('No odometry recorded, nothing to save.')
            return
        with open(OUTPUT_PATH, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t', 'x', 'y', 'yaw', 'speed'])
            writer.writerows(self.rows)
        self.get_logger().info(f'Saved {len(self.rows)} odometry points to {OUTPUT_PATH}')


def main(args=None):
    rclpy.init(args=args)
    node = LapRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
