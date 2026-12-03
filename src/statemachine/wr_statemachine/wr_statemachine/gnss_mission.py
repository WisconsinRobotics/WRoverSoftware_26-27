from geometry_msgs.msg import Point
from statemachine import StateChart, State
from std_msgs.msg import Float64, Int32
from wr_detection_msgs.msg import Aruco

from wr_nav.common import NavMode, is_valid_point
from wr_nav.geopos import GeoPos
from wr_nav.path import EPSILON
from wr_statemachine.statemachine_enum import StateMachineEnum

import polars as pl
from polars.exceptions import PolarsError


class GNSSMission(StateChart):
    "The state machine for the GNSS Mission"

    def __init__(self, smpublisher, smsubscriber, *args, **kwargs):
        self.smpublisher = smpublisher
        self.smsubscriber = smsubscriber
        self.waypoints = None
        self.last_waypoint = None
        self.progress = 0.0
        # NOTE: These subscribers have to be created here because it has mission-specific stuff.
        smsubscriber.create_subscription(
            Float64, "/trajectory_horizon", self.on_trajectory_horizon, 1
        )
        smsubscriber.create_subscription(Aruco, "/aruco", self.on_aruco, 10)
        super().__init__(*args, **kwargs)

    default = State(initial=True)
    traversal = State()
    approaching = State()
    blink = State()

    path = (
        default.to(traversal, cond=["is_active", "nav_ready"])
        | traversal.to(default, cond="mission_complete")
        | approaching.to(default, cond="mission_complete")
        | blink.to(default, cond="mission_complete")
        | traversal.to(approaching, cond="aruco_is_not_none")
        | approaching.to(blink, cond="reached_aruco")
        | blink.to(default)
    )

    "Conditional statements for state transition"

    def aruco_is_not_none(self) -> bool:
        return self.smsubscriber.aruco is not None

    def reached_aruco(self) -> bool:
        return self.smsubscriber.reached_target == NavMode.APPROACH

    def is_active(self):
        return self.smsubscriber.active_mission == StateMachineEnum.GNSS

    def nav_ready(self):
        """Checks to see if navigation is ready."""
        return (
            self.smpublisher.path_publisher.get_subscription_count() > 0
            and self.smpublisher.nav_publisher.get_subscription_count() > 0
            and self.smsubscriber.count_publishers("/trajectory_horizon") > 0
        )

    "Actions to be carried out during the state"

    def on_enter_traversal(self):
        """Load the planned route and hand it to navigation."""
        filename = self.smpublisher.get_parameter("trajectory_file").value

        # Load the waypoints from the parquet file.
        try:
            rows = pl.read_parquet(filename, columns=["lat", "lon"]).cast(pl.Float64)
            if rows.is_empty():
                raise ValueError("The route contains no waypoints.")
            valid_lat = pl.col("lat").is_between(-90, 90, closed="none")
            valid_lon = pl.col("lon").is_between(-180, 180)
            # Check if this route is valid.
            if not rows.select((valid_lat & valid_lon).fill_null(False).all()).item():
                raise ValueError("The route contains invalid coordinates.")
        except (OSError, PolarsError, TypeError, ValueError) as e:
            self.smpublisher.get_logger().error(
                f"gnss_mission: could not load {filename}: {e}"
            )
            self.smsubscriber.active_mission = StateMachineEnum.NOMISSION
            return

        self.waypoints = rows.select("lat", "lon").iter_rows()
        self.last_waypoint = None
        self.progress = 0.0
        self.smpublisher.nav_publisher.publish(Int32(data=NavMode.TRAJECTORY))

    def on_trajectory_horizon(self, msg: Float64):
        """
        Send navigation waypoints up until the distance that they want it to.
        Then, sends one more after that.
        """
        if self.waypoints is None or not self.is_active() or self.progress > msg.data:
            return

        # Exhaust waypoints until we are within range.
        for lat, lon in self.waypoints:
            point = GeoPos(lat, lon)
            if self.last_waypoint is not None:
                distance = self.last_waypoint.dist_to(point)
                if distance <= EPSILON:
                    continue
                self.progress += distance
            self.last_waypoint = point
            self.smpublisher.path_publisher.publish(Point(x=lat, y=lon))
            if self.progress > msg.data:
                break
        else:
            self.waypoints = None

    def on_exit_traversal(self):
        self.waypoints = None
        # The astronaut mission publishes its own mode when taking over.
        if self.smsubscriber.active_mission != StateMachineEnum.ASTRONAUT:
            self.smpublisher.nav_publisher.publish(Int32(data=NavMode.STOP))

    def on_enter_approaching(self):
        self.smsubscriber.reached_target = None
        if self.smsubscriber.aruco is not None:
            self.smpublisher.approach_publisher.publish(self.smsubscriber.aruco)
        self.smpublisher.nav_publisher.publish(Int32(data=NavMode.APPROACH))

    def on_aruco(self, msg: Aruco):
        if not self.approaching.is_active or not self.is_active():
            return
        point = msg.position
        if msg.detected and is_valid_point(point) and point.z > 0:
            self.smpublisher.approach_publisher.publish(point)

    def on_exit_approaching(self):
        if self.smsubscriber.active_mission != StateMachineEnum.ASTRONAUT:
            self.smpublisher.nav_publisher.publish(Int32(data=NavMode.STOP))

    def on_enter_blink(self):
        return None

    "Mission complete condition"

    def mission_complete(self):
        if self.smsubscriber.active_mission != StateMachineEnum.GNSS:
            return True
        return False
