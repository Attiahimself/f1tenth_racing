import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped

from follow_the_gap.follow_the_gap_node import FollowTheGap


class ReactiveNav(FollowTheGap):
    """Merges Milestone 1's wall geometry with Follow-the-Gap.

    Default behavior is to center between the left and right walls (a
    symmetric version of the Milestone 1 two-ray method -- no fixed-wall bias,
    so it doesn't drift toward one side in a straight corridor). Only when an
    obstacle is detected close ahead does it switch to Follow-the-Gap steering
    to actually maneuver around it, slowing down at the same time.
    """

    def __init__(self):
        super().__init__()
        self.get_logger().info('reactive_nav_node running (centering + gap-avoidance merge)')

        # Reuses Milestone 1's exact, already-validated two-ray PID constants
        # (wall_follow_node.py): same lookahead/theta/gains, just retargeted
        # at the live corridor center instead of a fixed wall distance.
        self.declare_parameter('center_lookahead', 1.0)
        self.declare_parameter('center_theta_deg', 50.0)
        self.declare_parameter('center_kp', 1.0)
        self.declare_parameter('center_ki', 0.0)
        self.declare_parameter('center_kd', 0.12)

        self.center_lookahead = self.get_parameter('center_lookahead').value
        self.center_theta = math.radians(self.get_parameter('center_theta_deg').value)
        self.center_kp = self.get_parameter('center_kp').value
        self.center_ki = self.get_parameter('center_ki').value
        self.center_kd = self.get_parameter('center_kd').value

        self.center_integral = 0.0
        self.prev_center_error = 0.0
        self.prev_time = self.get_clock().now()

    def get_range_at(self, scan_msg, angle_rad):
        index = round((angle_rad - scan_msg.angle_min) / scan_msg.angle_increment)
        index = max(0, min(index, len(scan_msg.ranges) - 1))
        r = scan_msg.ranges[index]
        if math.isnan(r) or math.isinf(r):
            return scan_msg.range_max
        return r

    def centering_error(self, scan_msg):
        """Milestone 1's two-ray geometry, run on the left wall, but with the
        desired distance set dynamically to half the live corridor width
        (left + right) instead of a fixed number -- so it tracks the true
        center of whatever width the car currently sees."""
        angle_b = math.pi / 2
        angle_a = angle_b - self.center_theta

        a = self.get_range_at(scan_msg, angle_a)
        b = self.get_range_at(scan_msg, angle_b)
        right = self.get_range_at(scan_msg, -math.pi / 2)

        alpha = math.atan2(a * math.cos(self.center_theta) - b, a * math.sin(self.center_theta))
        current_distance = b * math.cos(alpha)
        projected_distance = current_distance + self.center_lookahead * math.sin(alpha)

        desired_distance = (b + right) / 2.0
        # m=+1 (left-wall convention): too close to the left -> negative error -> steer right.
        return projected_distance - desired_distance

    def centering_steering(self, scan_msg):
        error = self.centering_error(scan_msg)

        now = self.get_clock().now()
        dt = (now - self.prev_time).nanoseconds / 1e9
        dt = dt if dt > 0 else 1e-3

        self.center_integral += error * dt
        derivative = (error - self.prev_center_error) / dt

        steering_angle = (self.center_kp * error + self.center_ki * self.center_integral
                          + self.center_kd * derivative)
        self.prev_center_error = error
        self.prev_time = now
        return max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))

    def scan_callback(self, scan_msg):
        ranges, lo, hi = self.preprocess(scan_msg)
        front_range = self.front_clearance(scan_msg, ranges)

        if front_range < self.slow_down_distance:
            # Something genuinely close ahead -- maneuver around it via the gap.
            bubbled = self.apply_safety_bubble(list(ranges), lo, hi)
            gap_start, gap_end = self.find_max_gap(bubbled, lo, hi)
            target_idx = self.best_point(bubbled, gap_start, gap_end)
            steering_angle = scan_msg.angle_min + target_idx * scan_msg.angle_increment
            steering_angle = max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))
            speed = self.speed_for(steering_angle) * self.obstacle_speed_scale(front_range)
        else:
            # Open ahead -- hold the center of the corridor.
            steering_angle = self.centering_steering(scan_msg)
            speed = self.speed_for(steering_angle)

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = speed
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveNav()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
