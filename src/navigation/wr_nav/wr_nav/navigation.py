# =============================================================================
# Background:
#   Autonomous navigation uses the rover's geographic position and heading to
#   drive toward a GNSS target. Localization supplies longitude, latitude, and
#   heading, while the swerve drive pipeline turns motion commands into wheel
#   speed and steering commands.
#
#   This node approximates the displacement to the target in east/north meters
#   to calculate the remaining distance and travel direction. It drives toward
#   the target using forward and strafe motion and stops once it reaches the
#   configured distance tolerance.
#
# =============================================================================
# Brief:
#   Uses the rover's pose to steer toward a GNSS target and publishes swerve
#   drive commands.
# =============================================================================
# Subscribes to:
#   '/pose' (geometry_msgs/Pose2D)
#       Description:
#           Retrieves our geographic coordinates and heading as a pose.
#       Format:
#           x: latitude (degrees)
#           y: longitude (degrees)
#           theta: heading (radians)
#       Example:
#           x: 43.07
#           y: -89.4
#           theta: 39.2
#   '/target_gnss' (geometry_msgs/Point)
#       Description:
#           Sets our current target GNSS coordinate.
#       Format:
#           x: latitude (degrees)
#           y: longitude (degrees)
#           z: ignored
#       Example:
#           x: 43.07
#           y: -89.4
#           z: 0.0
#   '/target_path' (geometry_msgs/Point)
#       Description:
#           Appends a coordinate onto the current path.
#       Format:
#           x: latitude (degrees)
#           y: longitude (degrees)
#           z: ignored
#       Example:
#           x: 43.07
#           y: -89.4
#           z: 0.0
#   '/target_3d' (geometry_msgs/Point)
#       Description:
#           Sets a target relative to the forward-facing camera.
#       Format:
#           x: right (millimeters)
#           y: down (millimeters, ignored)
#           z: forward (millimeters)
#   '/nav_mode' (std_msgs/Int32)
#       Description:
#           Sets the current navigation mode.
#       Example:
#           0 (STOP)
#           2 (TRACKING)
#           4 (TRAVERSAL)
#           5 (APPROACH)
#           6 (FOLLOWING)
#           7 (TRAJECTORY)
#   '/person' (wr_detection_msgs/Person)
#       Description:
#           Gets the astronaut's position relative to a forward-facing camera.
#       Format:
#           position.x: right (millimeters)
#           position.y: down (millimeters, ignored)
#           position.z: forward (millimeters)
#           gesture: ignored
#           confidence: ignored
#       Example:
#           position: {x: 0.0, y: 0.0, z: 2000.0}
#           gesture: 1
#           confidence: 0.9
#
# =============================================================================
# Publishes to:
#   '/target_reached' (std_msgs/Int32)
#       Description:
#           Publishes current nav mode once the nav mode's target has been fufilled.
#   '/swerve' (std_msgs/Float32MultiArray)
#       Description:
#           Desired rover motion, expressed with forward, strafe, and left/right trigger.
#       Format:
#           [forward, strafe, left_trigger, right_trigger]
#       Example:
#           # Idle
#           [0.0, 0.0, 1.0, 1.0]
#           # Forward
#           [1.0, 0.0, 1.0, 1.0]
# =============================================================================

import math
import random
import rclpy
from rclpy.time import Time
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, Float64, Int32
from geometry_msgs.msg import Point, Pose2D
from wr_detection_msgs.msg import Person

from wr_nav.path import PathFollower
from wr_nav.geopos import GeoPos
from wr_nav.common import (
    MM_TO_M,
    NavMode,
    has_timed_out,
    is_valid_point,
    normalize_angle,
)

# Default parameters
DEFAULT_HEADING_TOLERANCE = 40.0  # degrees
DEFAULT_DISTANCE_TOLERANCE = 2.0  # meters
DEFAULT_SLOWDOWN_DISTANCE = 3.0  # meters
DEFAULT_ROTATION_KP = 0.25
DEFAULT_PATH_ROTATION_KP = 0.5

# Timeouts and other validation values
GOOD_POSE_TIMEOUT = 1.0
GOOD_PERSON_TIMEOUT = 1.0
GOOD_APPROACH_TIMEOUT = 1.0
# TODO: should this be a rotation counter instead?
FINDING_TIMEOUT = 10.0

# Nav mode specific values
DANCE_LIMIT = 0.3  # maximum value to use for dancing
TRAVERSAL_SPEED = 0.3
APPROACH_SPEED = 0.3
MIN_DRIVE_SPEED = 0.05
FINDING_ROT = 0.15


def clamp(val, low, high):
    """Clamps val between low and high."""
    return max(low, min(high, val))


def distance_speed(
    distance: float,
    cruise_speed: float,
    stop_distance: float,
    slowdown_distance: float,
) -> float:
    # TODO: simplify?
    if distance <= stop_distance:
        return 0.0
    elif distance >= slowdown_distance:
        return cruise_speed
    minimum = min(MIN_DRIVE_SPEED, cruise_speed)
    return minimum + (cruise_speed - minimum) * (distance - stop_distance) / (
        slowdown_distance - stop_distance
    )


class Nav(Node):
    def __init__(self):
        super().__init__("nav")

        self.mode = NavMode.STOP  # not using change_mode is okay here
        self.traversal_target = None
        self.approach_target = None
        self.person = None
        self.last_dance_controls = (0.0, 0.0, 0.0)
        self.last_drive = (0.0, 0.0, 0.0)
        self.last_drive_time = self.get_clock().now()

        self.pose = None
        self.path = None

        self.last_pose = None
        self.last_person = None
        self.last_approach_target = None
        # Thankfully we don't NEED to set this one to None.
        self.last_mode_change = Time(seconds=0, clock_type=self.get_clock().clock_type)

        # Read startup values directly from the declared parameters, including overrides.
        self.heading_tolerance = math.radians(
            self.declare_parameter("heading_tolerance", DEFAULT_HEADING_TOLERANCE)
            .get_parameter_value()
            .double_value
        )
        self.dist_tolerance = (
            self.declare_parameter("dist_tolerance", DEFAULT_DISTANCE_TOLERANCE)
            .get_parameter_value()
            .double_value
        )
        self.slowdown_distance = self.declare_parameter(
            "slowdown_distance", DEFAULT_SLOWDOWN_DISTANCE
        ).value
        self.kp_rot = (
            self.declare_parameter("kp_rot", DEFAULT_ROTATION_KP)
            .get_parameter_value()
            .double_value
        )
        self.path_lookahead = self.declare_parameter("path_lookahead", 1.0).value
        self.path_kp_rot = self.declare_parameter(
            "path_kp_rot", DEFAULT_PATH_ROTATION_KP
        ).value
        self.path_tolerance = self.declare_parameter("path_tolerance", 0.5).value
        self.slew_rate = self.declare_parameter("slew_rate", 0.5).value

        # ---------------------------------------------------------------------
        # Pose Subscriber
        # ---------------------------------------------------------------------

        self.pose_subscriber_ = self.create_subscription(
            Pose2D, "/pose", self.pose_callback, 10
        )

        # ---------------------------------------------------------------------
        # Target Subscribers
        # ---------------------------------------------------------------------

        self.traversal_target_subscriber_ = self.create_subscription(
            Point, "/target_gnss", self.traversal_target_callback, 10
        )
        self.path_subscriber_ = self.create_subscription(
            Point,
            "/target_path",
            self.path_callback,
            QoSProfile(
                history=HistoryPolicy.KEEP_ALL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.approach_target_subscriber_ = self.create_subscription(
            Point, "/target_3d", self.approach_target_callback, 10
        )

        # ---------------------------------------------------------------------
        # Mode and Person Subscribers
        # ---------------------------------------------------------------------

        self.nav_mode_subscriber_ = self.create_subscription(
            Int32, "/nav_mode", self.nav_mode_callback, 10
        )
        self.person_subscriber_ = self.create_subscription(
            Person, "/person", self.person_callback, 10
        )

        # ---------------------------------------------------------------------
        # Swerve Publisher
        # ---------------------------------------------------------------------

        self.swerve_publisher_ = self.create_publisher(Float32MultiArray, "/swerve", 10)
        self.target_reached_publisher_ = self.create_publisher(
            Int32, "/target_reached", 10
        )
        self.path_horizon_publisher = self.create_publisher(
            Float64, "/trajectory_horizon", 1
        )

        # ---------------------------------------------------------------------
        # Main Nav Loop at 10Hz
        # ---------------------------------------------------------------------
        self.main_timer_ = self.create_timer(0.1, self.main_timer_callback)

        self.get_logger().info("Started nav node.")

    def pose_callback(self, msg: Pose2D):
        self.last_pose = self.get_clock().now()
        self.pose = msg

    def main_timer_callback(self):
        if self.mode in (NavMode.TRAVERSAL, NavMode.TRAJECTORY):
            if (
                self.last_pose is None
                or not is_valid_point(self.pose)
                or not -90.0 < self.pose.x < 90.0
                or not -180.0 <= self.pose.y <= 180.0
            ):
                self.publish_drive_helper(0.0, 0.0, 0.0)
                return
            # In case localization fails...
            if has_timed_out(self.last_pose, GOOD_POSE_TIMEOUT, self.get_clock().now()):
                self.get_logger().warning("wr_nav: no pose received in time, idling.")
                # Ideally, navigation should never change its own mode.
                # This should be passed to state machine.
                self.publish_drive_helper(0.0, 0.0, 0.0)
                return
        match self.mode:
            case NavMode.STOP:
                self.publish_drive_helper(0.0, 0.0, 0.0)
            case NavMode.DANCE:
                self.do_dance()
            case NavMode.TRACKING:
                self.do_tracking()
            case NavMode.FINDING:
                self.do_finding()
            case NavMode.TRAVERSAL:
                self.do_traversal()
            case NavMode.APPROACH:
                self.do_approach()
            case NavMode.FOLLOWING:
                self.do_following()
            case NavMode.TRAJECTORY:
                self.do_path()

    def nav_mode_callback(self, msg: Int32):
        """Changes our current navigation mode."""
        try:
            mode = NavMode(msg.data)
        except ValueError:
            self.get_logger().warning(f"wr_nav: unknown navigation mode {msg.data}.")
            return
        self.change_mode(mode)

    def person_callback(self, msg: Person):
        self.person = msg
        self.last_person = self.get_clock().now()

    def traversal_target_callback(self, msg: Point):
        try:
            self.traversal_target = GeoPos.from_point(msg)
        except ValueError:
            self.get_logger().warning("wr_nav: invalid GNSS target.")

    def path_callback(self, msg: Point):
        try:
            point = GeoPos.from_point(msg)
        except ValueError:
            self.get_logger().warning("wr_nav: invalid trajectory waypoint.")
            return
        if self.path is None:
            self.path = PathFollower(
                lookahead=self.path_lookahead,
                tolerance=self.path_tolerance,
            )
        self.path.append(point)

    def request_trajectory_horizon(self, progress: float):
        ahead = max(2.0 * self.path_lookahead, self.path_tolerance)
        self.path_horizon_publisher.publish(Float64(data=progress + ahead))

    def do_path(self):
        if self.path is None:
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return
        pos = GeoPos.from_point(self.pose)
        target = self.path.update(pos)
        self.request_trajectory_horizon(self.path.progress)
        if target is None:
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return
        error = normalize_angle(pos.angle_to(target) - self.pose.theta)
        distance = max(self.path.remaining, pos.dist_to(self.path.points[-1]))
        speed = distance_speed(
            distance,
            TRAVERSAL_SPEED,
            self.path_tolerance,
            self.slowdown_distance,
        )
        rot = clamp(self.path_kp_rot * error, -1.0, 1.0)
        self.publish_drive_helper(
            speed * math.cos(error), speed * math.sin(error), -rot
        )

    def approach_target_callback(self, msg: Point):
        self.approach_target = msg
        self.last_approach_target = self.get_clock().now()

    def do_finding(self):
        self.publish_drive_helper(0.0, 0.0, FINDING_ROT)
        # TODO: What to do here? What to pass to state machine?
        # Also, even if the robot finds the person, unless the state machine
        # updates the mode itself, the timeout will trigger as well.
        if has_timed_out(
            self.last_mode_change, FINDING_TIMEOUT, self.get_clock().now()
        ):
            self.get_logger().warning("wr_nav: exceeding finding timeout.")

    # TODO: Decide if we should use this...
    def do_dance(self):
        """The idea behind "dancing" is to wiggle ourself out of any tight spots."""
        self.last_dance_controls = tuple(
            clamp(c + random.choice([0.05, -0.05]), -DANCE_LIMIT, DANCE_LIMIT)
            for c in self.last_dance_controls
        )
        self.publish_drive_helper(*self.last_dance_controls)

    # TODO: This probably doesn't work
    def do_tracking(self):
        """Rotate in place to face the person relative to the camera."""
        if self.person is None or has_timed_out(
            self.last_person, GOOD_PERSON_TIMEOUT, self.get_clock().now()
        ):
            self.get_logger().warning("wr_nav: cannot find person.")
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return

        # x is probably cw
        pos = self.person.position
        if not is_valid_point(pos) or pos.z < 0.0:
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return
        err = math.atan2(-pos.x, pos.z)
        rot = clamp(self.kp_rot * err, -1.0, 1.0)
        self.publish_drive_helper(0.0, 0.0, rot)

    def do_traversal(self):
        """Navigates to a GNSS target by moving towards it in a straight line."""
        if self.traversal_target is None:
            self.get_logger().warning("wr_nav: using traversal mode without a target.")
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return
        pos = GeoPos.from_point(self.pose)
        dist = pos.dist_to(self.traversal_target)

        if dist <= self.dist_tolerance:
            self.publish_drive_helper(0.0, 0.0, 0.0)
            self.target_reached_publisher_.publish(Int32(data=self.mode))
            return

        err = normalize_angle(pos.angle_to(self.traversal_target) - self.pose.theta)
        speed = distance_speed(
            dist, TRAVERSAL_SPEED, self.dist_tolerance, self.slowdown_distance
        )
        self.publish_drive_helper(speed * math.cos(err), speed * math.sin(err), 0.0)

    def do_following(self):
        if self.person is None or has_timed_out(
            self.last_person, GOOD_PERSON_TIMEOUT, self.get_clock().now()
        ):
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return

        self.drive_to_3d_target(self.person.position)

    def do_approach(self):
        if self.approach_target is None or has_timed_out(
            self.last_approach_target, GOOD_APPROACH_TIMEOUT, self.get_clock().now()
        ):
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return

        self.drive_to_3d_target(self.approach_target)

    # TODO: See if this works, just a rough draft of a function
    def drive_to_3d_target(self, target: Point):
        """:param target: The 3D target in millimeters."""
        if not is_valid_point(target):
            self.publish_drive_helper(0.0, 0.0, 0.0)
            return
        # x is right, z is forward.
        right = target.x * MM_TO_M
        forward = target.z * MM_TO_M

        dist = math.hypot(right, forward)
        if dist <= self.dist_tolerance:
            self.publish_drive_helper(0.0, 0.0, 0.0)
            self.target_reached_publisher_.publish(Int32(data=self.mode))
            return

        # x is CW positive
        err = math.atan2(-right, forward)
        speed = distance_speed(
            dist, APPROACH_SPEED, self.dist_tolerance, self.slowdown_distance
        )
        if abs(err) < self.heading_tolerance:
            # Cosine scaling makes it so that speed scales with how oriented we are with a target.
            speed *= math.cos((math.pi / 2) * err / self.heading_tolerance)
        else:
            speed = 0.0
        rot = clamp(self.kp_rot * err, -1.0, 1.0)
        self.publish_drive_helper(speed, 0.0, rot)

    def change_mode(self, mode: NavMode):
        """Changes navigation mode."""
        if mode == NavMode.TRAJECTORY and mode != self.mode:
            self.request_trajectory_horizon(0.0)
        elif self.mode == NavMode.TRAJECTORY and mode != self.mode:
            self.path = None
        if mode == NavMode.DANCE:
            self.last_dance_controls = (0.0, 0.0, 0.0)
        self.last_mode_change = self.get_clock().now()
        self.mode = mode

    def publish_drive_helper(self, fwd: float, strafe: float, rot: float):
        """Publish swerve controls to /swerve."""
        now = self.get_clock().now()
        dt = clamp((now - self.last_drive_time).nanoseconds * 1e-9, 0.0, 0.1)
        command = (fwd, strafe, rot)
        if any(command):
            command = tuple(
                prev + clamp(target - prev, -self.slew_rate * dt, self.slew_rate * dt)
                for prev, target in zip(self.last_drive, command)
            )
        self.last_drive = command
        self.last_drive_time = now
        fwd, strafe, rot = command
        arr = Float32MultiArray(data=[fwd, strafe, rot, -rot])
        self.swerve_publisher_.publish(arr)

    def destroy_node(self):
        """Publish zero drive before shutdown."""
        try:
            if self.context.ok():
                self.publish_drive_helper(0.0, 0.0, 0.0)
        finally:
            super().destroy_node()


# =============================================================================
# Main
# =============================================================================


def main(args=None):
    rclpy.init(args=args)

    node = Nav()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
