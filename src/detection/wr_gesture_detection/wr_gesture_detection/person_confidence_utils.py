"""
Provides heuristic confidence estimation for gesture detection and person
depth estimation.

Depth confidence is derived from the number of available depth observations
and the estimated distance of the detected person.

Gesture confidence incorporates pose estimation confidence and the intended
temporal consistency of gesture observations.

These confidence values are heuristic reliability scores rather than
statistically calibrated probabilities of detection accuracy.
"""

from ultralytics.engine.results import Keypoints
from gesture import Gesture
import numpy as np
from temporal_gesture_tracker import TemporalGestureContainer

# ------------------------------
# Depth Confidence Settings
# ------------------------------

# Number of valid depth points required to achieve the maximum contribution
# from the depth point count.
BEST_NUM_POINTS = 50

# Maximum confidence contribution from the number of available depth points.
POINT_WEIGHT = 0.2

# Maximum confidence contribution from the estimated distance of the person.
DEPTH_WEIGHT = 0.5


# ------------------------------
# Gesture Confidence Settings
# ------------------------------

# Maintains a shared history of gesture observations for temporal analysis.
TEMPORAL_GESTURE_CONTAINER = TemporalGestureContainer()

# Confidence contribution from facial keypoints. Reliable facial keypoints
# are particularly important for identifying the person's orientation
# and reducing incorrect left/right arm assignments.
FACIAL_WEIGHT = 0.5

# Confidence contribution from shoulder, elbow, and wrist keypoints.
ARM_WEIGHT = 0.3

# Intended relative importance of temporal consistency when evaluating
# gesture reliability. Currently used in the normalization denominator.
TEMPORAL_WEIGHT = 0.4

# Intended relative importance of the proportion of matching historical
# gestures compared with their absolute number of observations.
TEMPORAL_PROPORTION_WEIGHT = 0.75

# Target proportion of matching observations within the temporal window.
# The proportion-based contribution is capped at this value.
DESIRED_TEMPORAL_PROPORTION = 0.60


def compute_depth_confidence(num_points: int, est_depth_mm: float):
    """
    Estimates the reliability of a person's depth measurement using the
    number of available depth points and the person's estimated distance.

    Confidence generally increases with the number of available depth
    observations and decreases as the estimated distance increases over
    typical operating distances.

    Args:
        num_points (int): Number of valid depth points used to calculate
            the estimated person depth.
        est_depth_mm (float): Estimated distance of the detected person
            from the camera, expressed in millimeters.

    Returns:
        float: A normalized heuristic depth confidence score. The score
            is intended to approach 1 for reliable measurements, but is
            not currently guaranteed to remain within [0, 1].

    Note:
        This is a temporary, empirically unvalidated implementation.
        The confidence functions were manually constructed using Desmos
        to approximate anticipated sensor failure characteristics.

        Future implementations should derive confidence from observed
        sensor performance and the statistical properties of the
        underlying depth measurements.
    """

    # Compute the confidence contribution from the number of valid depth
    # points. Quadratic scaling penalizes measurements supported by
    # relatively few observations.
    #
    # Additional observations beyond BEST_NUM_POINTS do not increase
    # this confidence contribution.
    point_conf = np.min(
        [(num_points**2 / BEST_NUM_POINTS**2) * POINT_WEIGHT, POINT_WEIGHT]
    )

    # Compute a distance-based confidence contribution using a heuristic
    # function intended to approximate reduced depth reliability at
    # greater distances.
    #
    # Convert the estimated depth from millimeters to meters before
    # evaluating the confidence function.
    depth_conf = np.min(
        [
            np.sqrt(est_depth_mm / 1000) / (est_depth_mm / 1000 + 0.01) - 0.1,
            DEPTH_WEIGHT,
        ]
    )

    # Normalize the combined confidence contributions relative to their
    # maximum possible positive contribution.
    conf = (point_conf + depth_conf) / (POINT_WEIGHT + DEPTH_WEIGHT)

    return conf


def compute_gesture_confidence(
    keypoints: Keypoints,
    gesture: Gesture,
    person_index=0,
):
    """
    Estimates the reliability of a detected gesture using spatial and
    temporal information.

    The confidence estimate incorporates three primary components:

        1. Facial keypoint confidence:
           Estimates the reliability of the person's facial landmarks,
           which help distinguish body orientation and anatomical sides.

        2. Arm keypoint confidence:
           Estimates the reliability of the shoulder, elbow, and wrist
           landmarks used for gesture classification.

        3. Temporal gesture consistency:
           Intended to estimate how consistently the currently detected
           gesture has appeared within the recent observation history.

    Args:
        keypoints (Keypoints): Ultralytics pose estimation results containing
            detected keypoints and their associated confidence values.
            The function assumes the standard 17-keypoint COCO ordering.

        gesture (Gesture): The currently classified gesture against which
            historical gesture observations are compared.

        person_index (int, optional): Index of the detected person within
            the provided keypoint results. Defaults to 0.

    Returns:
        float: A heuristic confidence score for the detected gesture,
            or 0 if keypoint confidence information is unavailable.

    Note:
        Temporal history is maintained externally through the shared
        TEMPORAL_GESTURE_CONTAINER. Calling this function does not
        automatically register the current gesture in that history.

        This score represents estimated detection reliability rather
        than a calibrated probability of correct gesture classification.
    """

    # 0) Validate the availability of keypoint confidence information.
    # Without confidence values, gesture reliability cannot be evaluated.
    if keypoints is None or keypoints.conf is None:
        return 0

    # Extract the confidence values associated with the selected person
    # and transfer them to a CPU-accessible NumPy array.
    confidence = keypoints.conf[person_index].cpu().numpy()

    # 1) Compute the confidence contributions from each component.

    # 1a) Compute facial keypoint confidence.
    # COCO keypoints 0-4 correspond to the nose, eyes, and ears.
    # These landmarks provide information about the person's orientation
    # and help prevent incorrect left/right arm assignments.
    #
    # NOTE: If a costume or other equipment obscures facial landmarks,
    # an alternative method of determining orientation may be necessary.
    facial_conf_avg = np.mean(confidence[0:5])
    facial_conf = facial_conf_avg * FACIAL_WEIGHT

    # 1b) Compute arm keypoint confidence.
    # COCO keypoints 5-10 correspond to the shoulders, elbows, and wrists.
    # These landmarks provide the primary spatial information used by
    # the gesture classifier.
    arm_conf_avg = np.mean(confidence[5:11])
    arm_conf = arm_conf_avg * ARM_WEIGHT

    # 1c) Compute temporal gesture confidence.
    # Retrieve observations recorded within the last three seconds to
    # evaluate the persistence of the currently detected gesture.
    historic_gestures = TEMPORAL_GESTURE_CONTAINER.get_last(3000)

    # In the absence of historical observations, no confidence contribution
    # is assigned to temporal consistency.
    temporal_conf = 0.0

    if historic_gestures is not None:
        num_matching_gestures = sum(
            entry.gesture == gesture for entry in historic_gestures
        )

        proportion = num_matching_gestures / historic_gestures.size

        # Normalize consistency relative to the desired matching proportion.
        proportion_conf = min(proportion / DESIRED_TEMPORAL_PROPORTION, 1.0)

        # Require at least five matching observations for full sample confidence.
        count_conf = min(num_matching_gestures / 5, 1.0)

        # Combine the two temporal confidence components.
        temporal_conf = (
            TEMPORAL_PROPORTION_WEIGHT * proportion_conf
            + (1 - TEMPORAL_PROPORTION_WEIGHT) * count_conf
        ) * TEMPORAL_WEIGHT  # Apply the current temporal proportion weighting.
        temporal_conf *= TEMPORAL_PROPORTION_WEIGHT

    # 2) Store the current gesture for future confidence estimates.
    TEMPORAL_GESTURE_CONTAINER.append(gesture)

    # Combine the spatial and temporal confidence contributions and
    # normalize them relative to their configured component weights.
    return (temporal_conf + arm_conf + facial_conf) / (
        TEMPORAL_WEIGHT + FACIAL_WEIGHT + ARM_WEIGHT
    )
