import csv
import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from ackermann_msgs.msg import AckermannDriveStamped
import tf2_ros
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

WAYPOINTS_PATH = '/sim_ws/src/slam_config/raceline_final.csv'
WHEELBASE = 0.3302  # ego_racecar.xacro


class PurePursuit(Node):
    """Tracks the recorded racing line using classic Pure Pursuit steering.

    The racing line was recorded from ground-truth odometry, so its waypoints
    live in the simulator's "map" frame. To actually drive off slam_toolbox's
    *localized* pose (not ground truth), we have to go through tf: the direct
    "map" -> "ego_racecar/base_link" edge is ground truth (published by
    gym_bridge), unaffected by localization. Only a frame that routes through
    "slam_map" (localization mode's own frame, published as a "slam_map" ->
    "map" correction) actually reflects the localization estimate. So the
    waypoints are converted into the "slam_map" frame once at startup, and
    the live car pose is looked up as "slam_map" -> "ego_racecar/base_link"
    on every control tick.
    """

    def __init__(self):
        super().__init__('pure_pursuit_node')

        self.declare_parameter('lookahead', 1.2)              # meters
        self.declare_parameter('speed_scale', 1.0)            # multiply waypoint speeds
        self.declare_parameter('max_speed', 5.0)
        self.declare_parameter('max_steering_angle', 0.4189)  # ~24 deg, sim limit
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('localized_frame', 'slam_map')
        self.declare_parameter('base_frame', 'ego_racecar/base_link')

        self.lookahead = self.get_parameter('lookahead').value
        self.speed_scale = self.get_parameter('speed_scale').value
        self.max_speed = self.get_parameter('max_speed').value
        self.max_steering_angle = self.get_parameter('max_steering_angle').value
        self.map_frame = self.get_parameter('map_frame').value
        self.localized_frame = self.get_parameter('localized_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.waypoints_map_frame = self.load_waypoints(WAYPOINTS_PATH)
        self.get_logger().info(f'Loaded {len(self.waypoints_map_frame)} waypoints '
                                f'from {WAYPOINTS_PATH} (in "{self.map_frame}" frame)')
        self.waypoints = None  # filled in once converted to the localized frame

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        self.init_timer = self.create_timer(0.5, self.try_convert_waypoints)
        control_period = 1.0 / self.get_parameter('control_rate_hz').value
        self.control_timer = self.create_timer(control_period, self.control_callback)

    @staticmethod
    def load_waypoints(path):
        waypoints = []
        with open(path) as f:
            reader = csv.DictReader(f)
            for r in reader:
                waypoints.append((float(r['x']), float(r['y']), float(r['v'])))
        return waypoints

    def try_convert_waypoints(self):
        """One-shot: rotate+translate every waypoint from the map frame into
        the localized frame, as soon as slam_toolbox's correction transform
        becomes available. Cancels itself once successful."""
        if self.waypoints is not None:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.localized_frame, self.map_frame, rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().info(f'Waiting for "{self.localized_frame}" <- "{self.map_frame}" '
                                    f'transform (localization not ready yet): {e}')
            return

        tx = t.transform.translation.x
        ty = t.transform.translation.y
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w
        yaw = 2.0 * math.atan2(qz, qw)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)

        converted = []
        for wx, wy, wv in self.waypoints_map_frame:
            nx = tx + cos_y * wx - sin_y * wy
            ny = ty + sin_y * wx + cos_y * wy
            converted.append((nx, ny, wv))
        self.waypoints = converted
        self.get_logger().info(f'Converted {len(converted)} waypoints into "{self.localized_frame}" frame '
                                f'(offset from ground truth: dx={tx:.3f} dy={ty:.3f} dyaw={math.degrees(yaw):.2f} deg)')
        self.init_timer.cancel()

    def closest_index(self, x, y):
        best_i, best_d = 0, float('inf')
        for i, (wx, wy, _) in enumerate(self.waypoints):
            d = (wx - x) ** 2 + (wy - y) ** 2
            if d < best_d:
                best_d, best_i = d, i
        return best_i

    def find_target(self, x, y):
        n = len(self.waypoints)
        start = self.closest_index(x, y)
        for offset in range(n):
            i = (start + offset) % n
            wx, wy, wv = self.waypoints[i]
            if math.hypot(wx - x, wy - y) >= self.lookahead:
                return wx, wy, wv
        # Path shorter than lookahead anywhere — fall back to farthest point found
        return self.waypoints[start]

    def control_callback(self):
        if self.waypoints is None:
            return  # still waiting on the localization transform

        try:
            t = self.tf_buffer.lookup_transform(
                self.localized_frame, self.base_frame, rclpy.time.Time(),
                timeout=Duration(seconds=0.05))
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f'No localized pose available yet: {e}', throttle_duration_sec=2.0)
            return

        x = t.transform.translation.x
        y = t.transform.translation.y
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w
        yaw = 2.0 * math.atan2(qz, qw)

        tx, ty, tv = self.find_target(x, y)
        dx, dy = tx - x, ty - y

        # Rotate the world-frame vector to the car's vehicle frame (x-forward, y-left)
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy

        lookahead_actual = math.hypot(local_x, local_y)
        if lookahead_actual < 1e-3:
            curvature = 0.0
        else:
            curvature = 2.0 * local_y / (lookahead_actual ** 2)

        steering_angle = math.atan(WHEELBASE * curvature)
        steering_angle = max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))

        speed = min(tv * self.speed_scale, self.max_speed)

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = speed
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
