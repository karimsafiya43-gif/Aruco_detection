
#!/usr/bin/env python3

import math

import cv2
import numpy as np
import rclpy
import message_filters

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose, TransformStamped
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Int32MultiArray, Float32MultiArray

from cv_bridge import CvBridge


class ZEDArucoDepthNode(Node):

    def __init__(self):
        super().__init__('zed_aruco_depth_node')

        # --------------------------------------------------
        # PARAMETERS
        # --------------------------------------------------

        self.declare_parameter('marker_size', 0.20)
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('show_window', True)

        self.declare_parameter('rgb_topic',
            '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('depth_topic',
            '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('camera_info_topic',
            '/zed/zed_node/rgb/color/rect/camera_info')

        self.declare_parameter('sync_slop', 0.10)
        self.declare_parameter('min_valid_depth_pixels', 5)
        self.declare_parameter('max_reprojection_error', 2.0)
        # max_range is used only to validate depth-image samples.
        self.declare_parameter('max_range', 10.0)

        # PnP estimates are retained up to this sanity limit.
        self.declare_parameter('max_detection_range', 20.0)

        # Farther than this: publish a point on the viewing ray,
        # but do not broadcast the marker's actual TF.
        self.declare_parameter('transform_range_threshold', 3.0)
        self.declare_parameter('direction_point_distance', 2.0)

        # A near marker must remain consistent for consecutive frames.
        self.declare_parameter('stable_position_threshold', 0.05)
        self.declare_parameter('stable_orientation_threshold_deg', 10.0)
        self.declare_parameter('stable_frames_required', 5)
        self.declare_parameter('pose_smoothing_alpha', 0.30)

        self.declare_parameter('log_every_n_frames', 10)

        self.marker_size = float(
            self.get_parameter('marker_size').value)
        self.show_window = bool(
            self.get_parameter('show_window').value)

        self.rgb_topic = str(
            self.get_parameter('rgb_topic').value)
        self.depth_topic = str(
            self.get_parameter('depth_topic').value)
        self.camera_info_topic = str(
            self.get_parameter('camera_info_topic').value)

        self.sync_slop = float(
            self.get_parameter('sync_slop').value)
        self.min_valid_depth_pixels = int(
            self.get_parameter('min_valid_depth_pixels').value)
        self.max_reprojection_error = float(
            self.get_parameter('max_reprojection_error').value)
        self.max_range = float(
            self.get_parameter('max_range').value)
        self.max_detection_range = float(
            self.get_parameter('max_detection_range').value)
        self.transform_range_threshold = float(
            self.get_parameter('transform_range_threshold').value)
        self.direction_point_distance = float(
            self.get_parameter('direction_point_distance').value)
        self.stable_position_threshold = float(
            self.get_parameter('stable_position_threshold').value)
        self.stable_orientation_threshold_deg = float(
            self.get_parameter('stable_orientation_threshold_deg').value)
        self.stable_orientation_threshold_rad = math.radians(
            self.stable_orientation_threshold_deg)
        self.stable_frames_required = max(
            1, int(self.get_parameter('stable_frames_required').value))
        self.pose_smoothing_alpha = float(
            self.get_parameter('pose_smoothing_alpha').value)
        self.log_every_n_frames = max(
            1, int(self.get_parameter('log_every_n_frames').value))

        if self.marker_size <= 0:
            raise ValueError('marker_size must be positive')

        if self.sync_slop < 0:
            raise ValueError('sync_slop cannot be negative')

        if self.max_reprojection_error <= 0:
            raise ValueError('max_reprojection_error must be positive')
        if self.transform_range_threshold <= 0:
            raise ValueError('transform_range_threshold must be positive')
        if self.direction_point_distance <= 0:
            raise ValueError('direction_point_distance must be positive')
        if self.max_detection_range <= self.transform_range_threshold:
            raise ValueError(
                'max_detection_range must be greater than transform_range_threshold')
        if self.stable_position_threshold <= 0:
            raise ValueError('stable_position_threshold must be positive')
        if not (0 < self.stable_orientation_threshold_deg <= 180):
            raise ValueError(
                'stable_orientation_threshold_deg must be in (0, 180]')
        if not (0 < self.pose_smoothing_alpha <= 1):
            raise ValueError('pose_smoothing_alpha must be in (0, 1]')

        self.bridge = CvBridge()
        self.frame_count = 0

        # Per-marker state used by the temporal stability gate.
        self.pose_tracks = {}

        # --------------------------------------------------
        # ARUCO DICTIONARY AND DETECTOR
        # --------------------------------------------------

        dictionary_name = str(
            self.get_parameter('dictionary').value)

        if not hasattr(cv2.aruco, dictionary_name):
            raise ValueError(
                f'Unsupported ArUco dictionary: {dictionary_name}')

        dictionary_id = getattr(cv2.aruco, dictionary_name)

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            dictionary_id)

        if hasattr(cv2.aruco, 'DetectorParameters'):
            self.detector_parameters = (
                cv2.aruco.DetectorParameters())
        else:
            self.detector_parameters = (
                cv2.aruco.DetectorParameters_create())

        p = self.detector_parameters

        # Candidate marker size and shape
        p.minMarkerPerimeterRate = 0.03
        p.maxMarkerPerimeterRate = 1.0
        p.minDistanceToBorder = 5
        p.polygonalApproxAccuracyRate = 0.03

        # Adaptive thresholding
        p.adaptiveThreshWinSizeMin = 3
        p.adaptiveThreshWinSizeMax = 27
        p.adaptiveThreshWinSizeStep = 4
        p.adaptiveThreshConstant = 7

        # Subpixel corner localization
        p.cornerRefinementMethod = (
            cv2.aruco.CORNER_REFINE_SUBPIX)
        p.cornerRefinementMaxIterations = 50
        p.cornerRefinementMinAccuracy = 0.01

        # Small-marker decoding
        p.perspectiveRemovePixelPerCell = 6
        p.perspectiveRemoveIgnoredMarginPerCell = 0.13
        p.errorCorrectionRate = 0.5
        p.maxErroneousBitsInBorderRate = 0.25

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(
                self.dictionary, p)
        else:
            self.detector = None

        # IPPE_SQUARE requires this exact object-point order.
        half = self.marker_size / 2.0

        self.object_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float32)

        # --------------------------------------------------
        # SYNCHRONIZED CAMERA SUBSCRIBERS
        # --------------------------------------------------

        self.rgb_sub = message_filters.Subscriber(
            self,
            Image,
            self.rgb_topic,
            qos_profile=qos_profile_sensor_data)

        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            self.depth_topic,
            qos_profile=qos_profile_sensor_data)

        self.info_sub = message_filters.Subscriber(
            self,
            CameraInfo,
            self.camera_info_topic,
            qos_profile=qos_profile_sensor_data)

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub, self.info_sub],
            queue_size=10,
            slop=self.sync_slop)

        self.sync.registerCallback(self.image_callback)

        # --------------------------------------------------
        # PUBLISHERS
        # --------------------------------------------------

        self.pose_pub = self.create_publisher(
            PoseArray, '/aruco/poses', 10)

        self.ids_pub = self.create_publisher(
            Int32MultiArray, '/aruco/ids', 10)

        # Each array entry has this order:
        # [id, pnp_range, pnp_z, depth_range, depth_z,
        #  reprojection_error, valid_depth_pixel_count]
        # Unavailable depth values are NaN.
        self.measurements_pub = self.create_publisher(
            Float32MultiArray, '/aruco/measurements', 10)

        # A direction point is NOT the marker pose. It is a point
        # direction_point_distance metres from the camera along the ray.
        self.direction_pub = self.create_publisher(
            PoseArray, '/aruco/directions', 10)

        self.direction_ids_pub = self.create_publisher(
            Int32MultiArray, '/aruco/direction_ids', 10)

        # Only stable, in-range marker poses are broadcast as TF.
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            'ZED ArUco node started | '
            f'dictionary={dictionary_name} | '
            f'marker_size={self.marker_size:.3f} m')

    # ==================================================
    # DEPTH CONVERSION
    # ==================================================

    def convert_depth(self, msg):

        depth = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='passthrough')

        if msg.encoding == '32FC1':
            return np.asarray(depth, dtype=np.float32)

        if msg.encoding == '16UC1':
            # ZED 16-bit registered depth is interpreted here
            # as millimetres. Verify the encoding/units on your
            # actual driver before using this branch.
            return np.asarray(depth, dtype=np.float32) / 1000.0

        raise ValueError(
            f'Unsupported depth encoding: {msg.encoding}')

    # ==================================================
    # ROBUST DEPTH SAMPLE INSIDE THE MARKER
    # ==================================================

    def get_marker_depth(self, depth, corners):

        height, width = depth.shape[:2]
        points = corners.reshape(4, 2).astype(np.float32)

        if not np.all(np.isfinite(points)):
            return None, 0

        polygon = np.round(points).astype(np.int32)

        mask = np.zeros((height, width), dtype=np.uint8)
        cv2.fillPoly(mask, [polygon], 255)

        # Avoid the black border and surrounding background.
        # Reduce erosion for very small image-space markers.
        side_pixels = np.linalg.norm(
            points[1] - points[0])

        erosion_size = 5 if side_pixels >= 40 else 3
        kernel = np.ones(
            (erosion_size, erosion_size), dtype=np.uint8)

        mask = cv2.erode(mask, kernel, iterations=1)

        values = depth[mask > 0]

        valid = values[
            np.isfinite(values) &
            (values > 0.0) &
            (values <= self.max_range)
        ]

        if valid.size < self.min_valid_depth_pixels:
            return None, int(valid.size)

        return float(np.median(valid)), int(valid.size)

    # ==================================================
    # PIXEL + OPTICAL-AXIS DEPTH TO CAMERA XYZ
    # ==================================================

    @staticmethod
    def depth_to_3d(u, v, z, K):

        fx = K[0, 0]
        fy = K[1, 1]
        cx = K[0, 2]
        cy = K[1, 2]

        if fx <= 0 or fy <= 0 or z <= 0:
            return None

        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        return np.array([x, y, z], dtype=np.float64)

    # ==================================================
    # ROTATION MATRIX TO QUATERNION
    # ==================================================

    @staticmethod
    def rotation_to_quaternion(R):

        trace = np.trace(R)

        if trace > 0:
            s = math.sqrt(trace + 1.0) * 2.0
            qw = 0.25 * s
            qx = (R[2, 1] - R[1, 2]) / s
            qy = (R[0, 2] - R[2, 0]) / s
            qz = (R[1, 0] - R[0, 1]) / s

        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = math.sqrt(
                1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            qw = (R[2, 1] - R[1, 2]) / s
            qx = 0.25 * s
            qy = (R[0, 1] + R[1, 0]) / s
            qz = (R[0, 2] + R[2, 0]) / s

        elif R[1, 1] > R[2, 2]:
            s = math.sqrt(
                1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            qw = (R[0, 2] + R[2, 0]) / s
            qx = (R[0, 1] + R[1, 0]) / s
            qy = 0.25 * s
            qz = (R[1, 2] + R[2, 1]) / s

        else:
            s = math.sqrt(
                1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            qw = (R[1, 0] + R[0, 1]) / s
            qx = (R[0, 2] + R[2, 0]) / s
            qy = (R[1, 2] + R[2, 1]) / s
            qz = 0.25 * s

        quaternion = np.array([qx, qy, qz, qw])

        norm = np.linalg.norm(quaternion)
        if norm > 0:
            quaternion /= norm

        return tuple(float(x) for x in quaternion)

    # ==================================================
    # TEMPORAL POSE STABILITY AND TF BROADCAST
    # ==================================================

    def update_pose_stability(self, marker_id, position, rotation):
        """
        Accept a pose only after stable_frames_required consecutive frames.

        A jump above either configured threshold restarts the count.
        Translation and quaternion are exponentially smoothed after
        the candidate passes the frame-to-frame jump checks.
        """
        position = np.asarray(position, dtype=np.float64).reshape(3)
        rotation = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
        quaternion = np.asarray(
            self.rotation_to_quaternion(rotation), dtype=np.float64)

        previous = self.pose_tracks.get(int(marker_id))
        consecutive = (
            previous is not None and
            self.frame_count - previous['last_seen_frame'] == 1
        )

        stable_count = 1
        smoothed_position = position.copy()
        smoothed_quaternion = quaternion.copy()

        if consecutive:
            position_jump = float(np.linalg.norm(
                position - previous['last_position']))

            relative_rotation = previous['last_rotation'].T @ rotation
            cos_angle = (float(np.trace(relative_rotation)) - 1.0) / 2.0
            cos_angle = float(np.clip(cos_angle, -1.0, 1.0))
            orientation_jump = math.acos(cos_angle)

            if (
                position_jump <= self.stable_position_threshold and
                orientation_jump <= self.stable_orientation_threshold_rad
            ):
                stable_count = previous['stable_count'] + 1
                alpha = self.pose_smoothing_alpha

                smoothed_position = (
                    (1.0 - alpha) * previous['smoothed_position'] +
                    alpha * position
                )

                previous_q = previous['smoothed_quaternion'].copy()
                current_q = quaternion.copy()

                # q and -q represent the same rotation. Align signs
                # before interpolation to avoid cancelling quaternions.
                if float(np.dot(previous_q, current_q)) < 0.0:
                    current_q = -current_q

                smoothed_quaternion = (
                    (1.0 - alpha) * previous_q + alpha * current_q
                )
                q_norm = float(np.linalg.norm(smoothed_quaternion))
                if q_norm > 1e-12:
                    smoothed_quaternion /= q_norm
                else:
                    smoothed_quaternion = current_q
            # Otherwise this frame becomes the first frame of a new streak.
        else:
            position_jump = float('inf')
            orientation_jump = float('inf')

        self.pose_tracks[int(marker_id)] = {
            'last_position': position.copy(),
            'last_rotation': rotation.copy(),
            'last_seen_frame': self.frame_count,
            'stable_count': stable_count,
            'smoothed_position': smoothed_position.copy(),
            'smoothed_quaternion': smoothed_quaternion.copy(),
        }

        is_stable = stable_count >= self.stable_frames_required
        return (
            is_stable,
            smoothed_position,
            smoothed_quaternion,
            stable_count,
            position_jump,
            math.degrees(orientation_jump)
        )

    def broadcast_marker_transform(
        self, marker_id, stamp, frame_id, position, quaternion
    ):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = frame_id
        transform.child_frame_id = f'aruco_{int(marker_id)}'

        transform.transform.translation.x = float(position[0])
        transform.transform.translation.y = float(position[1])
        transform.transform.translation.z = float(position[2])

        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])

        self.tf_broadcaster.sendTransform(transform)

    # ==================================================
    # MAIN CALLBACK
    # ==================================================

    def image_callback(self, rgb_msg, depth_msg, info_msg):

        self.frame_count += 1

        try:
            image = self.bridge.imgmsg_to_cv2(
                rgb_msg, desired_encoding='bgr8')

            depth = self.convert_depth(depth_msg)

        except Exception as exc:
            self.get_logger().error(
                f'Image conversion failed: {exc}')
            return

        if depth.shape[:2] != image.shape[:2]:
            self.get_logger().error(
                'RGB/depth dimensions differ. '
                'Use registered depth aligned to rectified RGB.')
            return

        K = np.asarray(
            info_msg.k, dtype=np.float64).reshape(3, 3)

        if K[0, 0] <= 0 or K[1, 1] <= 0:
            self.get_logger().warning(
                'Invalid camera intrinsics in CameraInfo')
            return

        # The selected image is rectified. Its matching CameraInfo
        # must correspond to this same rectified image.
        D = np.zeros((5, 1), dtype=np.float64)

        if self.detector is not None:
            corners, ids, rejected = (
                self.detector.detectMarkers(image))
        else:
            corners, ids, rejected = cv2.aruco.detectMarkers(
                image, self.dictionary,
                parameters=self.detector_parameters)

        poses = PoseArray()
        poses.header = rgb_msg.header
        poses.header.frame_id = (
            info_msg.header.frame_id or
            rgb_msg.header.frame_id)

        marker_ids = []
        measurement_data = []

        direction_poses = PoseArray()
        direction_poses.header = poses.header
        direction_ids = []

        if ids is not None:

            cv2.aruco.drawDetectedMarkers(image, corners, ids)

            for i, marker_id in enumerate(ids.flatten()):

                image_points = corners[i].reshape(
                    4, 2).astype(np.float32)

                center = image_points.mean(axis=0)
                u, v = np.round(center).astype(int)

                if not (
                    0 <= u < image.shape[1] and
                    0 <= v < image.shape[0]
                ):
                    continue

                depth_z, valid_depth_count = (
                    self.get_marker_depth(depth, corners[i]))

                depth_position = None
                depth_range = float('nan')

                if depth_z is not None:
                    depth_position = self.depth_to_3d(
                        float(center[0]),
                        float(center[1]),
                        depth_z,
                        K)

                    if depth_position is not None:
                        depth_range = float(
                            np.linalg.norm(depth_position))

                # ------------------------------------------
                # PNP POSE: inspect planar candidate solutions
                # ------------------------------------------

                try:
                    result = cv2.solvePnPGeneric(
                        self.object_points,
                        image_points,
                        K,
                        D,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE)

                    success = bool(result[0])

                    if not success:
                        continue

                    rvecs = result[1]
                    tvecs = result[2]

                except (cv2.error, IndexError, TypeError) as exc:
                    self.get_logger().warning(
                        f'PnP failed for ID {marker_id}: {exc}')
                    continue

                candidates = []

                for rvec_candidate, tvec_candidate in zip(
                    rvecs, tvecs
                ):
                    t = np.asarray(
                        tvec_candidate, dtype=np.float64).reshape(3)

                    if not np.all(np.isfinite(t)):
                        continue

                    if t[2] <= 0:
                        continue

                    if np.linalg.norm(t) > self.max_detection_range:
                        continue

                    projected, _ = cv2.projectPoints(
                        self.object_points,
                        rvec_candidate,
                        tvec_candidate,
                        K,
                        D)

                    projected = projected.reshape(4, 2)

                    errors = np.linalg.norm(
                        projected - image_points, axis=1)

                    reprojection_error = float(np.mean(errors))

                    if not np.isfinite(reprojection_error):
                        continue

                    candidates.append((
                        reprojection_error,
                        rvec_candidate,
                        tvec_candidate))

                if not candidates:
                    continue

                # Choose the positive-depth candidate with the
                # lowest reprojection error.
                candidates.sort(key=lambda item: item[0])

                reprojection_error, rvec, tvec = candidates[0]

                if reprojection_error > self.max_reprojection_error:
                    self.get_logger().warning(
                        f'ID={marker_id} rejected: '
                        f'reprojection error='
                        f'{reprojection_error:.2f}px')
                    continue

                R, _ = cv2.Rodrigues(rvec)

                raw_position = np.asarray(
                    tvec, dtype=np.float64).reshape(3)
                x, y, z = raw_position
                pnp_range = float(np.linalg.norm(raw_position))

                # Keep the raw measurement record for diagnostics.
                measurement_data.extend([
                    float(marker_id),
                    pnp_range,
                    float(z),
                    depth_range,
                    depth_z if depth_z is not None else float('nan'),
                    reprojection_error,
                    float(valid_depth_count)
                ])

                cv2.circle(
                    image, (u, v), 4, (0, 255, 0), -1)

                # --------------------------------------------------
                # FAR MARKER: publish only a point on its viewing ray
                # --------------------------------------------------
                if pnp_range > self.transform_range_threshold:
                    # Do not retain an old near-range stability streak.
                    self.pose_tracks.pop(int(marker_id), None)

                    ray_point = (
                        raw_position / pnp_range
                    ) * self.direction_point_distance

                    direction_pose = Pose()
                    direction_pose.position.x = float(ray_point[0])
                    direction_pose.position.y = float(ray_point[1])
                    direction_pose.position.z = float(ray_point[2])

                    # The ray point has no marker orientation.
                    direction_pose.orientation.w = 1.0

                    direction_poses.poses.append(direction_pose)
                    direction_ids.append(int(marker_id))

                    direction_label = (
                        f'ID:{marker_id} FAR:{pnp_range:.2f}m '
                        f'RAY:{self.direction_point_distance:.2f}m'
                    )
                    cv2.putText(
                        image, direction_label,
                        (max(5, u - 100), max(25, v - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 165, 255), 2)
                    continue

                # --------------------------------------------------
                # NEAR MARKER: require consecutive stable poses
                # --------------------------------------------------
                (
                    is_stable,
                    stable_position,
                    stable_quaternion,
                    stable_count,
                    position_jump,
                    orientation_jump_deg
                ) = self.update_pose_stability(
                    int(marker_id), raw_position, R)

                if not is_stable:
                    status_label = (
                        f'ID:{marker_id} VERIFY '
                        f'{stable_count}/{self.stable_frames_required}'
                    )
                    cv2.putText(
                        image, status_label,
                        (max(5, u - 100), max(25, v - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 165, 255), 2)

                    if self.frame_count % self.log_every_n_frames == 0:
                        self.get_logger().info(
                            f'ID={marker_id}: waiting for stable pose '
                            f'({stable_count}/{self.stable_frames_required}); '
                            f'position jump={position_jump:.3f}m, '
                            f'orientation jump={orientation_jump_deg:.2f}deg'
                        )
                    continue

                # Only this stable pose is published as the accepted pose.
                pose = Pose()
                pose.position.x = float(stable_position[0])
                pose.position.y = float(stable_position[1])
                pose.position.z = float(stable_position[2])

                pose.orientation.x = float(stable_quaternion[0])
                pose.orientation.y = float(stable_quaternion[1])
                pose.orientation.z = float(stable_quaternion[2])
                pose.orientation.w = float(stable_quaternion[3])

                poses.poses.append(pose)
                marker_ids.append(int(marker_id))

                # Broadcast camera_frame -> aruco_<ID> only after
                # the near-range pose has passed the stability gate.
                self.broadcast_marker_transform(
                    int(marker_id),
                    rgb_msg.header.stamp,
                    poses.header.frame_id,
                    stable_position,
                    stable_quaternion
                )

                cv2.drawFrameAxes(
                    image, K, D, rvec, tvec,
                    self.marker_size * 0.5)

                depth_text = (
                    f'{depth_z:.2f}m'
                    if depth_z is not None else 'N/A')

                label = (
                    f'ID:{marker_id} '
                    f'PnP:{pnp_range:.2f}m '
                    f'STABLE '
                    f'Depth:{depth_text}')

                cv2.putText(
                    image, label,
                    (max(5, u - 100), max(25, v - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 255, 0), 2)

                if (
                    self.frame_count % self.log_every_n_frames == 0
                ):
                    if depth_position is not None:
                        self.get_logger().info(
                            f'ID={marker_id} | '
                            f'PnP XYZ=({x:.3f},{y:.3f},{z:.3f})m | '
                            f'PnP range={pnp_range:.3f}m | '
                            f'Depth Z={depth_z:.3f}m | '
                            f'Depth range={depth_range:.3f}m | '
                            f'|PnP Z-depth Z|={abs(z-depth_z):.3f}m | '
                            f'Reprojection={reprojection_error:.2f}px | '
                            f'Valid depth pixels={valid_depth_count}'
                        )
                    else:
                        self.get_logger().info(
                            f'ID={marker_id} | '
                            f'PnP range={pnp_range:.3f}m | '
                            f'Depth unavailable | '
                            f'Reprojection={reprojection_error:.2f}px'
                        )

        self.pose_pub.publish(poses)

        # These IDs correspond only to stable, in-range entries in poses.
        id_msg = Int32MultiArray()
        id_msg.data = marker_ids
        self.ids_pub.publish(id_msg)

        # Far markers produce ray points, not marker transforms.
        self.direction_pub.publish(direction_poses)
        direction_id_msg = Int32MultiArray()
        direction_id_msg.data = direction_ids
        self.direction_ids_pub.publish(direction_id_msg)

        measurement_msg = Float32MultiArray()
        measurement_msg.data = measurement_data
        self.measurements_pub.publish(measurement_msg)

        if self.show_window:
            cv2.imshow('ZED 2i ArUco Range Estimation', image)
            cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)
    node = None

    try:
        node = ZEDArucoDepthNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        print(f'Fatal ArUco node error: {exc}')
        raise

    finally:
        cv2.destroyAllWindows()

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

