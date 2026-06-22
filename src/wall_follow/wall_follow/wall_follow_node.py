import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class WallFollow(Node):
    """Follows a wall at a fixed distance using two LiDAR rays + PID steering."""

    def __init__(self):
        super().__init__('wall_follow_node')

        # Levine map spawn (sx=0, sy=0, stheta=0) sits ~0.2m from the left
        # wall and ~1.5m from the right wall, facing down a long corridor —
        # following the left wall is the natural choice from this start pose.
        self.declare_parameter('side', 'left')            # 'right' or 'left'
        self.declare_parameter('desired_distance', 1.0)   # meters from wall
        self.declare_parameter('lookahead', 1.0)          # meters projected ahead
        self.declare_parameter('theta_deg', 50.0)         # angle between the two rays
        self.declare_parameter('kp', 1.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.12)
        self.declare_parameter('max_speed', 1.5)
        self.declare_parameter('max_steering_angle', 0.4189)  # ~24 deg, sim limit

        self.side = self.get_parameter('side').value
        self.desired_distance = self.get_parameter('desired_distance').value
        self.lookahead = self.get_parameter('lookahead').value
        self.theta = math.radians(self.get_parameter('theta_deg').value)
        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value
        self.max_speed = self.get_parameter('max_speed').value
        self.max_steering_angle = self.get_parameter('max_steering_angle').value

        # LaserScan angles increase counterclockwise from angle_min, so the
        # right side of the car is at negative angles, left side positive.
        self.m = -1.0 if self.side == 'right' else 1.0

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = self.get_clock().now()

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    def get_range(self, scan_msg, angle_rad):
        index = round((angle_rad - scan_msg.angle_min) / scan_msg.angle_increment)
        index = max(0, min(index, len(scan_msg.ranges) - 1))
        r = scan_msg.ranges[index]
        if math.isnan(r) or math.isinf(r):
            return scan_msg.range_max
        return r

    def get_error(self, scan_msg):
        angle_b = self.m * (math.pi / 2)
        angle_a = angle_b - self.m * self.theta

        a = self.get_range(scan_msg, angle_a)
        b = self.get_range(scan_msg, angle_b)

        alpha = math.atan2(a * math.cos(self.theta) - b, a * math.sin(self.theta))
        current_distance = b * math.cos(alpha)
        projected_distance = current_distance + self.lookahead * math.sin(alpha)

        # Positive steering_angle turns left: too close to the right wall (m=-1)
        # should produce positive error (steer left, away from it), and too
        # close to the left wall (m=1) should produce negative error.
        return self.m * (projected_distance - self.desired_distance)

    def pid_control(self, error):
        now = self.get_clock().now()
        dt = (now - self.prev_time).nanoseconds / 1e9
        dt = dt if dt > 0 else 1e-3

        self.integral += error * dt
        derivative = (error - self.prev_error) / dt

        steering_angle = self.kp * error + self.ki * self.integral + self.kd * derivative
        steering_angle = max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))

        self.prev_error = error
        self.prev_time = now
        return steering_angle

    def speed_for(self, steering_angle):
        angle_deg = math.degrees(abs(steering_angle))
        if angle_deg < 10.0:
            return self.max_speed
        elif angle_deg < 20.0:
            return self.max_speed * 0.6
        else:
            return self.max_speed * 0.3

    def scan_callback(self, scan_msg):
        error = self.get_error(scan_msg)
        steering_angle = self.pid_control(error)

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = self.speed_for(steering_angle)
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = WallFollow()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
