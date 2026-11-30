# =============================================================================
# TODO
# =============================================================================
# Subscribes to:
#   '/pose' (geometry_msgs/Pose2D)
#       x: latitude (degrees)
#       y: longitude (degrees)
#       theta: ignored
#   '/target_gnss' (geometry_msgs/Point)
#       x: target latitude (degrees)
#       y: target longitude (degrees)
#       z: ignored
#   '/nav_mode' (std_msgs/Int32)
#       data: 4 enables distance publishing; other modes disable it
# =============================================================================
# Publishes to:
#   '/distance_to_target' (std_msgs/Float32)
#       data: horizontal distance to the target (meters)
# =============================================================================

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Pose2D
from std_msgs.msg import Float32, Int32
from wr_nav.geopos import GeoPos

TRAVERSAL_MODE = 4


class Distance(Node):
    def __init__(self):
        super().__init__("distance")

        self.pose = None
        self.traversal_target = None
        self.nav_mode = 0

        self.localization_subscriber_ = self.create_subscription(
            Pose2D, "/pose", self.localization_callback, 10
        )
        self.traversal_target_subscriber_ = self.create_subscription(
            Point, "/target_gnss", self.traversal_target_callback, 10
        )
        self.nav_mode_subscriber_ = self.create_subscription(
            Int32, "/nav_mode", self.nav_mode_callback, 10
        )
        self.distance_publisher_ = self.create_publisher(
            Float32, "/distance_to_target", 10
        )

        self.get_logger().info("Started distance node.")

    def localization_callback(self, msg: Pose2D):
        self.pose = msg
        self.publish_distance()

    def traversal_target_callback(self, msg: Point):
        try:
            self.traversal_target = GeoPos.from_point(msg)
        except ValueError:
            self.get_logger().warning("wr_distance: invalid traversal target given.")
            return
        self.publish_distance()

    def nav_mode_callback(self, msg: Int32):
        self.nav_mode = msg.data
        self.publish_distance()

    def publish_distance(self):
        if (
            self.nav_mode != TRAVERSAL_MODE
            or self.pose is None
            or self.traversal_target is None
        ):
            return
        try:
            distance = self.traversal_target.dist_to(self.pose)
        except ValueError:
            return
        self.distance_publisher_.publish(Float32(data=distance))


# =============================================================================
# Main
# =============================================================================


def main(args=None):
    rclpy.init(args=args)

    node = Distance()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
