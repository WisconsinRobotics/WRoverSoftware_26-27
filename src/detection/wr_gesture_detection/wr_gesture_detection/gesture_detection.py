import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point
from wr_detection_msgs.msg import Person
from wr_detection_msgs.msg import Image

import wr_gesture_detection.gesture_classification_utils as gesture_classification_utils
from wr_gesture_detection.gesture import Gesture

import tensorflow as tf
from ultralytics import YOLO
import numpy as np

from ament_index_python.packages import get_package_share_directory
import os


class GestureDetection(Node):
    def __init__(self):
        super().__init__("gesture_detection_node")

        pkg_share = get_package_share_directory("wr_gesture_detection")
        model_path = os.path.join(pkg_share, "models", "saved_model.weights.h5")

        # load classifier model from weights
        self.classifier = tf.keras.models.Sequential(
            [
                tf.keras.layers.Input((44,)),
                tf.keras.layers.Dropout(0.2),
                tf.keras.layers.Dense(20, activation="relu"),
                tf.keras.layers.Dropout(0.4),
                tf.keras.layers.Dense(10, activation="relu"),
                tf.keras.layers.Dense(6, activation="softmax"),
            ]
        )
        self.classifier.load_weights(model_path)

        # load YOLO model
        self.yolo_model = YOLO("yolo26n-pose.pt")
        self.yolo_model

        self.subscription = self.create_subscription(
            Image, "/image", self.gesture_callback, 10
        )

        self.publisher = self.create_publisher(Person, "/person", 10)

        self.get_logger().info("Starting GestureDetection node")

    def gesture_callback(self, msg: Image):
        # reshape image from message
        img = np.array(msg.image)
        img = img.reshape((msg.width, msg.height))
        self.get_logger().info(f"Received image with dimensions {img.shape}")

        # get YOLO keypoints
        results = self.yolo_model(img, conf=0.5, verbose=False)
        predicted_gesture = "NONE"
        processed_keypoints = (
            gesture_classification_utils.process_keypoints_for_classification(
                results[0].keypoints
            )
        )

        if processed_keypoints is None:
            self.get_logger().info("Person not detected.")
            return

        # predict gesture using classifier
        keypts_only = gesture_classification_utils.normalize_figure(
            results[0].keypoints
        ).ravel()
        keypts_only = np.expand_dims(keypts_only, axis=0)
        prediction = np.argmax(self.classifier.predict(keypts_only), axis=1)
        predicted_gesture = Gesture(prediction[0]).name

        person = Person()

        # define person position
        person_point = Point()
        person_point.x = 0.0
        person_point.y = 0.0
        person_point.z = 0.0
        person.position = person_point

        # define person gesture
        person.gesture = predicted_gesture

        # define person confidence
        person.confidence = 0.0

        self.get_logger().info(
            f"Person: {person_point}, {Gesture(person.gesture).name}, {person.position}"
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
