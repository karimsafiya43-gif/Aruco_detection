#!/usr/bin/env python3
"""Standalone ArUco detection, pose and distance estimation for a webcam.

Run from the repository root:
    python3 webcam_detector/scripts/webcam_aruco.py

The camera calibration YAML must match the webcam and image resolution.
"""

from pathlib import Path
import time

import cv2
import cv2.aruco as aruco
import numpy as np
import yaml


PROJECT_DIR = Path(__file__).resolve().parents[1]
CONFIG_DIR = PROJECT_DIR / "config"


def load_yaml(path):
    """Read a YAML file and return its contents as a dictionary."""
    with path.open("r", encoding="utf-8") as file:
        data = yaml.safe_load(file)

    if not isinstance(data, dict):
        raise ValueError(f"Expected a YAML mapping in {path}")

    return data


def load_camera_calibration(path):
    """Load K and distortion coefficients from the calibration YAML."""
    data = load_yaml(path)

    try:
        width = int(data["image_width"])
        height = int(data["image_height"])
        camera_matrix = np.asarray(
            data["camera_matrix"]["data"], dtype=np.float64
        ).reshape(3, 3)
        distortion = np.asarray(
            data["distortion_coefficients"]["data"], dtype=np.float64
        ).reshape(-1, 1)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(
            f"Calibration YAML has an unexpected format: {path}"
        ) from exc

    if width <= 0 or height <= 0:
        raise ValueError("Calibration image dimensions must be positive.")

    if camera_matrix[0, 0] <= 0 or camera_matrix[1, 1] <= 0:
        raise ValueError("Camera focal lengths in the YAML must be positive.")

    if not np.isfinite(camera_matrix).all() or not np.isfinite(distortion).all():
        raise ValueError("Calibration YAML contains non-finite values.")

    return camera_matrix, distortion, width, height


def create_aruco_detector(dictionary_name):
    """Create an ArUco detector compatible with old and new OpenCV APIs."""
    if not hasattr(aruco, dictionary_name):
        raise ValueError(f"Unknown ArUco dictionary: {dictionary_name}")

    dictionary_id = getattr(aruco, dictionary_name)
    dictionary = aruco.getPredefinedDictionary(dictionary_id)

    if hasattr(aruco, "DetectorParameters"):
        parameters = aruco.DetectorParameters()
    else:
        parameters = aruco.DetectorParameters_create()

    # Sub-pixel corner refinement can improve pose stability.
    if hasattr(aruco, "CORNER_REFINE_SUBPIX"):
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX

    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(dictionary, parameters)

        def detect(gray_image):
            return detector.detectMarkers(gray_image)
    else:
        def detect(gray_image):
            return aruco.detectMarkers(
                gray_image, dictionary, parameters=parameters
            )

    return detect


def rotation_matrix_to_rpy(rotation):
    """Convert a 3x3 rotation matrix to roll, pitch and yaw in radians."""
    sy = np.sqrt(rotation[0, 0] ** 2 + rotation[1, 0] ** 2)
    singular = sy < 1e-6

    if not singular:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        pitch = np.arctan2(-rotation[2, 0], sy)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        pitch = np.arctan2(-rotation[2, 0], sy)
        yaw = 0.0

    return roll, pitch, yaw


def marker_object_points(marker_size):
    """Square corners in the order required by SOLVEPNP_IPPE_SQUARE."""
    half = marker_size / 2.0
    return np.array(
        [
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float32,
    )


def estimate_marker_pose(image_corners, camera_matrix, distortion, marker_size):
    """Estimate marker pose and choose the valid IPPE solution.

    Returns rvec, tvec, rotation matrix, XYZ, Euclidean range and
    reprojection RMS, or None when a valid pose cannot be found.
    """
    image_points = np.asarray(image_corners, dtype=np.float32).reshape(4, 2)
    object_points = marker_object_points(marker_size)

    candidates = []

    # A planar square can have two IPPE pose solutions. Compare their
    # reprojection errors and keep the valid solution with the lower error.
    try:
        result = cv2.solvePnPGeneric(
            object_points,
            image_points,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )

        success, rvecs, tvecs = result[:3]

        if success:
            for rvec, tvec in zip(rvecs, tvecs):
                tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)
                rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)

                if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
                    continue
                if tvec[2, 0] <= 0:
                    continue

                projected, _ = cv2.projectPoints(
                    object_points, rvec, tvec, camera_matrix, distortion
                )
                residual = projected.reshape(4, 2) - image_points
                reprojection_rms = float(
                    np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))
                )
                candidates.append(
                    (reprojection_rms, rvec, tvec)
                )
    except cv2.error:
        # Older builds may not support solvePnPGeneric/IPPE consistently.
        candidates = []

    if candidates:
        reprojection_rms, rvec, tvec = min(
            candidates, key=lambda item: item[0]
        )
    else:
        # Compatibility fallback. This still uses the known square size and
        # calibrated camera, but does not compare the two IPPE solutions.
        try:
            success, rvec, tvec = cv2.solvePnP(
                object_points,
                image_points,
                camera_matrix,
                distortion,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
        except cv2.error:
            return None

        if not success:
            return None

        tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)
        rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)

        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            return None
        if tvec[2, 0] <= 0:
            return None

        projected, _ = cv2.projectPoints(
            object_points, rvec, tvec, camera_matrix, distortion
        )
        residual = projected.reshape(4, 2) - image_points
        reprojection_rms = float(
            np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))
        )

    rotation, _ = cv2.Rodrigues(rvec)
    x, y, z = tvec.reshape(3)
    distance = float(np.linalg.norm(tvec))

    return {
        "rvec": rvec,
        "tvec": tvec,
        "rotation": rotation,
        "xyz": (float(x), float(y), float(z)),
        "distance": distance,
        "reprojection_rms": reprojection_rms,
    }


def main():
    webcam_config_path = CONFIG_DIR / "webcam_params.yaml"
    webcam_config = load_yaml(webcam_config_path)

    calibration_path = CONFIG_DIR / webcam_config.get(
        "calibration_file", "camera_calibration.yaml"
    )

    camera_matrix, distortion, calibrated_width, calibrated_height = (
        load_camera_calibration(calibration_path)
    )

    camera_index = int(webcam_config.get("camera_index", 2))
    frame_width = int(webcam_config.get("image_width", 640))
    frame_height = int(webcam_config.get("image_height", 480))
    fps = int(webcam_config.get("fps", 30))
    fourcc = str(webcam_config.get("fourcc", "MJPG"))
    marker_size = float(webcam_config.get("marker_size_m", 0.169))
    dictionary_name = str(
        webcam_config.get("dictionary", "DICT_4X4_50")
    )

    if marker_size <= 0:
        raise ValueError("marker_size_m must be positive.")

    if len(fourcc) != 4:
        raise ValueError("fourcc must contain exactly four characters.")

    if (frame_width, frame_height) != (
        calibrated_width, calibrated_height
    ):
        raise ValueError(
            "Webcam resolution in webcam_params.yaml does not match "
            "camera_calibration.yaml. Use the calibrated resolution "
            f"{calibrated_width}x{calibrated_height}."
        )

    detect_markers = create_aruco_detector(dictionary_name)

    print("\n" + "=" * 62)
    print("  LENOVO WEBCAM - ARUCO DETECTION AND POSE ESTIMATION")
    print("=" * 62)
    print(f"  Camera index       : {camera_index}")
    print(f"  Requested size     : {frame_width} x {frame_height}")
    print(f"  Dictionary         : {dictionary_name}")
    print(f"  Marker side length : {marker_size:.3f} m")
    print(f"  Calibration file   : {calibration_path}")
    print("=" * 62)

    cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        raise RuntimeError(
            f"Could not open camera index {camera_index}. "
            "Check webcam_params.yaml and /dev/video devices."
        )

    cap.set(
        cv2.CAP_PROP_FOURCC,
        cv2.VideoWriter_fourcc(*fourcc),
    )
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, frame_width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, frame_height)
    cap.set(cv2.CAP_PROP_FPS, fps)

    last_log_time = 0.0

    try:
        print("\nPress q or Esc in the camera window to quit.")

        while True:
            ret, frame = cap.read()
            if not ret:
                print("[ERROR] Failed to read a frame from the webcam.")
                break

            height, width = frame.shape[:2]
            if (width, height) != (calibrated_width, calibrated_height):
                raise RuntimeError(
                    f"Webcam returned {width}x{height}, but calibration "
                    f"is for {calibrated_width}x{calibrated_height}. "
                    "Set the camera to the calibrated resolution."
                )

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detect_markers(gray)

            terminal_lines = []

            if ids is not None and len(ids) > 0:
                aruco.drawDetectedMarkers(frame, corners, ids)

                for marker_corners, marker_id in zip(
                    corners, ids.flatten()
                ):
                    pose = estimate_marker_pose(
                        marker_corners,
                        camera_matrix,
                        distortion,
                        marker_size,
                    )

                    if pose is None:
                        continue

                    x, y, z = pose["xyz"]
                    distance = pose["distance"]
                    rvec = pose["rvec"]
                    tvec = pose["tvec"]
                    reprojection_rms = pose["reprojection_rms"]

                    roll, pitch, yaw = rotation_matrix_to_rpy(
                        pose["rotation"]
                    )
                    roll, pitch, yaw = np.degrees(
                        [roll, pitch, yaw]
                    )

                    cv2.drawFrameAxes(
                        frame,
                        camera_matrix,
                        distortion,
                        rvec,
                        tvec,
                        marker_size * 0.5,
                        2,
                    )

                    marker_xy = marker_corners.reshape(4, 2)
                    text_x = max(5, int(marker_xy[:, 0].min()))
                    text_y = max(22, int(marker_xy[:, 1].min()) - 12)

                    lines = [
                        f"ID: {int(marker_id)}",
                        f"XYZ: {x:.3f}, {y:.3f}, {z:.3f} m",
                        f"Distance: {distance:.3f} m",
                    ]

                    for line_index, line in enumerate(lines):
                        cv2.putText(
                            frame,
                            line,
                            (text_x, text_y + line_index * 22),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.55,
                            (0, 255, 0),
                            2,
                            cv2.LINE_AA,
                        )

                    terminal_lines.append(
                        f"ID={int(marker_id)} | "
                        f"X={x:.3f} Y={y:.3f} Z={z:.3f} m | "
                        f"Range={distance:.3f} m | "
                        f"RPY=({roll:.1f}, {pitch:.1f}, {yaw:.1f}) deg | "
                        f"Reprojection RMS={reprojection_rms:.2f} px"
                    )
            else:
                cv2.putText(
                    frame,
                    "No ArUco marker detected",
                    (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )

            now = time.monotonic()
            if terminal_lines and now - last_log_time >= 1.0:
                for line in terminal_lines:
                    print(line)
                last_log_time = now

            cv2.imshow("Lenovo Webcam - ArUco Detection", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                break

    finally:
        cap.release()
        cv2.destroyAllWindows()
        print("\nWebcam released. ArUco detector stopped.")


if __name__ == "__main__":
    try:
        main()
    except (FileNotFoundError, KeyError, ValueError, RuntimeError) as exc:
        print(f"\n[ERROR] {exc}")
        raise SystemExit(1)
