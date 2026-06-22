import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class FollowTheGap(Node):
    """Reactive obstacle avoidance: steers toward the deepest point in the widest open gap."""

    def __init__(self):
        super().__init__('follow_the_gap_node')

        self.declare_parameter('fov_deg', 180.0)          # field of view considered, centered on front
        self.declare_parameter('max_range', 4.0)          # ranges beyond this are clipped (m) -- the "map scale"
        self.declare_parameter('bubble_radius_frac', 0.15)       # safety bubble, as a fraction of max_range
        self.declare_parameter('free_space_threshold_frac', 0.05)  # "blocked" cutoff, as a fraction of max_range
        self.declare_parameter('slow_down_frac', 0.5)     # front-clearance fraction of max_range that triggers slowing
        self.declare_parameter('front_cone_deg', 20.0)    # half-angle of the forward cone checked for obstacles
        self.declare_parameter('min_speed_scale', 0.25)   # floor on how much an obstacle ahead can slow us down
        self.declare_parameter('max_speed', 2.0)
        self.declare_parameter('max_steering_angle', 0.4189)  # ~24 deg, sim limit

        self.fov = math.radians(self.get_parameter('fov_deg').value)
        self.max_range = self.get_parameter('max_range').value
        # Bubble/threshold distances scale with max_range, so they stay sensible
        # whether we're looking 2m ahead in a tight corridor or 10m on an open track.
        self.bubble_radius = self.get_parameter('bubble_radius_frac').value * self.max_range
        self.free_space_threshold = self.get_parameter('free_space_threshold_frac').value * self.max_range
        self.slow_down_distance = self.get_parameter('slow_down_frac').value * self.max_range
        self.front_cone = math.radians(self.get_parameter('front_cone_deg').value)
        self.min_speed_scale = self.get_parameter('min_speed_scale').value
        self.max_speed = self.get_parameter('max_speed').value
        self.max_steering_angle = self.get_parameter('max_steering_angle').value

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    def preprocess(self, scan_msg):
        """Clip to the front FOV and to max_range, replacing invalid readings with max_range."""
        ranges = list(scan_msg.ranges)
        for i, r in enumerate(ranges):
            if math.isnan(r) or math.isinf(r) or r > self.max_range:
                ranges[i] = self.max_range

        half_fov = self.fov / 2.0
        lo = max(0, round((-half_fov - scan_msg.angle_min) / scan_msg.angle_increment))
        hi = min(len(ranges) - 1, round((half_fov - scan_msg.angle_min) / scan_msg.angle_increment))
        return ranges, lo, hi

    def apply_safety_bubble(self, ranges, lo, hi):
        """Zero out a window around the closest point so we never aim through it."""
        closest_idx = min(range(lo, hi + 1), key=lambda i: ranges[i])
        closest_range = max(ranges[closest_idx], 0.05)
        angle_increment = self.fov / max(1, (hi - lo))
        bubble_width = int(math.atan2(self.bubble_radius, closest_range) / angle_increment)

        start = max(lo, closest_idx - bubble_width)
        end = min(hi, closest_idx + bubble_width)
        for i in range(start, end + 1):
            ranges[i] = 0.0
        return ranges

    def find_max_gap(self, ranges, lo, hi):
        """Return (start, end) indices of the longest run of free space in [lo, hi]."""
        best_start, best_len = lo, 0
        cur_start, cur_len = lo, 0
        for i in range(lo, hi + 1):
            if ranges[i] > self.free_space_threshold:
                if cur_len == 0:
                    cur_start = i
                cur_len += 1
                if cur_len > best_len:
                    best_len = cur_len
                    best_start = cur_start
            else:
                cur_len = 0
        return best_start, best_start + best_len - 1

    def best_point(self, ranges, start, end):
        """Deepest point within the widest gap."""
        return max(range(start, end + 1), key=lambda i: ranges[i])

    def speed_for(self, steering_angle):
        angle_deg = math.degrees(abs(steering_angle))
        if angle_deg < 10.0:
            return self.max_speed
        elif angle_deg < 20.0:
            return self.max_speed * 0.6
        else:
            return self.max_speed * 0.3

    def front_clearance(self, scan_msg, ranges):
        """Closest range within a narrow forward cone -- "is something ahead?"."""
        lo = round((-self.front_cone - scan_msg.angle_min) / scan_msg.angle_increment)
        hi = round((self.front_cone - scan_msg.angle_min) / scan_msg.angle_increment)
        lo = max(0, lo)
        hi = min(len(ranges) - 1, hi)
        return min(ranges[lo:hi + 1])

    def obstacle_speed_scale(self, front_range):
        """Ramp speed down the closer an obstacle gets directly ahead, so the
        steering has time to maneuver around it instead of reacting at the last moment."""
        if front_range >= self.slow_down_distance:
            return 1.0
        scale = front_range / self.slow_down_distance
        return max(self.min_speed_scale, scale)

    def scan_callback(self, scan_msg):
        ranges, lo, hi = self.preprocess(scan_msg)
        front_range = self.front_clearance(scan_msg, ranges)

        ranges = self.apply_safety_bubble(ranges, lo, hi)
        gap_start, gap_end = self.find_max_gap(ranges, lo, hi)
        target_idx = self.best_point(ranges, gap_start, gap_end)

        steering_angle = scan_msg.angle_min + target_idx * scan_msg.angle_increment
        steering_angle = max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))

        speed = self.speed_for(steering_angle) * self.obstacle_speed_scale(front_range)

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = speed
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FollowTheGap()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
