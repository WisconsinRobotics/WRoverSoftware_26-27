import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from std_msgs.msg import Int32
from geometry_msgs.msg import Point
from wr_detection_msgs.msg import Person
from wr_gesture_detection.gesture import Gesture


class GestureDetection(Node):
    def __init__(self):
        super().__init__("gesture_detection_node")

        self.subscription = self.create_subscription(
            Int32, "/image", self.gesture_callback, 10
        )

        self.publisher = self.create_publisher(Person, "/person", 10)

        self.get_logger().info("Running GestureDetection node")

    def gesture_callback(self, msg: Pose):
        person = Person()

        # define person position
        person_point = Point()
        person_point.x = 0.0
        person_point.y = 0.0
        person_point.z = 0.0
        person.position = person_point

        # define person gesture
        person.gesture = 1

        # define person confidence
        person.confidence = 0.0

        self.get_logger().info(
            f"Person: {person_point}, {Gesture(person.gesture)}, {person.position}"
        )


def main(args=None):

    rclpy.init(args=args)
    node = GestureDetection()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
