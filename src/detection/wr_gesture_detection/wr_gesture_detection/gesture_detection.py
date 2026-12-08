import rclpy
from rclpy.node import Node

from std_msgs.msg import Int32
from geometry_msgs.msg import Point
from wr_detection_msgs.msg import Person
from wr_detection_msgs.msg import Image
from wr_gesture_detection.gesture import Gesture

import tensorflow as tf
from ultralytics import YOLO

from ament_index_python.packages import get_package_share_directory
import os


class GestureDetection(Node):
    def __init__(self):
        super().__init__("gesture_detection_node")

        pkg_share = get_package_share_directory("wr_gesture_detection")
        model_path = os.path.join(pkg_share, "models", "saved_model.weights.h5")

        # load classifier model from weights
        model = tf.keras.models.Sequential(
            [
                tf.keras.layers.Input((44,)),
                tf.keras.layers.Dropout(0.2),
                tf.keras.layers.Dense(20, activation="relu"),
                tf.keras.layers.Dropout(0.4),
                tf.keras.layers.Dense(10, activation="relu"),
                tf.keras.layers.Dense(6, activation="softmax"),
            ]
        )
        model.load_weights(model_path)

        # load YOLO model
        yolo_model = YOLO("yolo26n-pose.pt")
        yolo_model

        self.subscription = self.create_subscription(
            Image, "/image", self.gesture_callback, 10
        )

        self.publisher = self.create_publisher(Person, "/person", 10)

        self.get_logger().info("Running GestureDetection node")

    def gesture_callback(self, msg: Int32):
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
