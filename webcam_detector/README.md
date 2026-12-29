# Standalone webcam ArUco detector

This folder provides a non-ROS 2 ArUco detector for a regular laptop webcam.
It is separate from the existing ROS 2 and ZED 2i packages.

## Features

- Opens the Lenovo FHD webcam through OpenCV.
- Detects markers from the DICT_4X4_50 dictionary.
- Loads the Lenovo webcam calibration matrix and distortion coefficients.
- Estimates marker translation (X, Y, Z) and orientation (roll, pitch, yaw).
- Calculates straight-line distance from the camera origin to the marker origin.
- Draws the marker outline and 3D coordinate axes.
- Supports both newer and older OpenCV ArUco detector APIs.

## Configuration

Edit config/webcam_params.yaml to change the camera index, resolution,
dictionary, marker size, or calibration filename.

The supplied settings are:

- Camera index: 2 (Lenovo FHD Webcam, normally /dev/video2 on this machine)
- Resolution: 640 x 480
- Dictionary: DICT_4X4_50
- Marker side length: 0.169 m
- Calibration RMS reprojection error: approximately 0.39653 pixels

The marker size must be the measured side length of the OUTER BLACK SQUARE,
from one outer black edge to the opposite outer black edge. Do not include
the surrounding white margin. If 0.169 m includes the white margin, measure
the black square again and update marker_size_m.

The calibration file belongs to this particular webcam at 640 x 480.
Do not use it with another camera or a different resolution without recalibrating.

## Dependencies

Use a Python environment with:

- Python 3
- NumPy
- PyYAML
- OpenCV with the contrib ArUco module (cv2.aruco)

For a virtual environment, install NumPy and PyYAML with:

    python3 -m pip install numpy PyYAML

Do not install a second OpenCV package blindly if OpenCV is already working
in your environment. First check:

    python3 -c "import cv2; print(cv2.__version__); print(hasattr(cv2, 'aruco'))"

If cv2.aruco is missing, install a compatible OpenCV-contrib build into the
same Python environment that will run this script.

## Run

From the repository root:

    python3 webcam_detector/scripts/webcam_aruco.py

Show a printed marker from DICT_4X4_50 to the camera. Press q or Esc in the
preview window to stop.

## Understanding the output

- X: horizontal translation in the camera coordinate frame, in metres.
- Y: vertical translation in the camera coordinate frame, in metres.
- Z: depth along the camera optical axis, in metres.
- Distance: Euclidean distance to the marker coordinate-frame origin:

      distance = sqrt(X*X + Y*Y + Z*Z)

- Roll, pitch, yaw: marker orientation relative to the camera, in degrees.
- Reprojection RMS: image-space fitting error for the estimated marker pose,
  in pixels. It is not the same metric as the camera-calibration RMS.

A webcam has no independent depth sensor. This distance is inferred from the
known marker side length and calibrated camera intrinsics using planar pose
estimation; it is not a stereo/depth-camera measurement.

## Troubleshooting

- If camera index 2 cannot be opened, check v4l2-ctl --list-devices and update
  camera_index in config/webcam_params.yaml.
- If the script reports a resolution mismatch, make the webcam output 640x480
  or recalibrate at the resolution it actually provides.
- If no marker is detected, verify that the printed marker uses DICT_4X4_50,
  is sharply focused, well lit, and large enough in the image.
- If pose or distance is inaccurate, recheck the physical black-square side
  length and ensure the calibration file belongs to this same webcam.
