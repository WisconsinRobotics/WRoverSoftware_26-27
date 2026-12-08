import cv2
import numpy as np
from numpy.typing import NDArray

# ------------------------------
# Setup
# ------------------------------
# Setup the ArUco tag detector.
ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters()
ARUCO_DETECTOR = cv2.aruco.ArucoDetector(ARUCO_DICT, ARUCO_PARAMS)

# ------------------------------
# Constants
# ------------------------------
TAG_HALF_WIDTH_MILLIMETERS = 100  # Millimeters used for consistency.
TAG_DIMENSIONS = np.array(
    [
        [-TAG_HALF_WIDTH_MILLIMETERS, TAG_HALF_WIDTH_MILLIMETERS, 0.0],
        [TAG_HALF_WIDTH_MILLIMETERS, TAG_HALF_WIDTH_MILLIMETERS, 0.0],
        [TAG_HALF_WIDTH_MILLIMETERS, -TAG_HALF_WIDTH_MILLIMETERS, 0.0],
        [-TAG_HALF_WIDTH_MILLIMETERS, -TAG_HALF_WIDTH_MILLIMETERS, 0.0],
    ],
    dtype=np.float32,
)


# ------------------------------
# Core Functionality
# ------------------------------
def detect_aruco_tags(
    image: NDArray, cameraMatrix: NDArray, distortionCoefficients: NDArray
):
    """
    Computes and returns the 3D position (relative to the camera, in mm) of the all detected tag targets.
    If no valid tag can be found, returns an empty numpy array.

    All returned tags are in sorted confidence order, with lower indexes being better.
    Confidence is measured in pixels and represents reprojection error.
    """
    # OpenCV already preprocesses the image. Thus preprocessing is likely unnecessary.
    # Thus, instantly throw the image into the ArUco detector.
    corners, ids, rejected = ARUCO_DETECTOR.detectMarkers(image)
    if ids is None:
        return np.array([])

    # 1) Find the best tag target (Whichever has the lowest reprojection error)
    tags = []
    for id, tag_corners in zip(ids.flatten(), corners):
        # a) Solve for the 3D position of the ArUco tags.
        success, rvect, tvect = cv2.solvePnP(
            objectPoints=TAG_DIMENSIONS,
            imagePoints=tag_corners,  # type: ignore
            cameraMatrix=cameraMatrix,
            distCoeffs=distortionCoefficients,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )

        # b) If 3D pose estimation fails, skip to the next tag.
        if not success:
            continue

        # c) Compute a confidence score for this tag.
        # c-I) Reproject the detected tags onto the image.
        projected_points, _ = cv2.projectPoints(
            TAG_DIMENSIONS, rvect, tvect, cameraMatrix, distortionCoefficients
        )
        tag_corners = tag_corners.reshape(-1, 2)
        projected_points = projected_points.reshape(-1, 2)

        # c-II) Compute the Root Mean Square (RMS) reprojection error.
        # NOTE: This is measured in pixels. Lower is better.
        rms_err = cv2.norm(projected_points, tag_corners, cv2.NORM_L2) / np.sqrt(
            len(projected_points)
        )

        # d) Add the tag to the array.
        tags[len(tags)] = [id, tvect, rms_err]

    # 2) Return all observed tag targets, ranked by confidence.
    tags = np.array(tags)
    sorted_indices = np.argsort(tags[:, 2])
    sorted_tags = tags[sorted_indices]

    return sorted_tags
