#!/usr/bin/env python3

import math
from collections import deque

import numpy as np
import rclpy

from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster


class ArucoPoseValidator(Node):
    """
    Validates the raw PoseArray + ID-array pair from aruco.py.

    Far markers (> transform_range_threshold):
      - no marker TF is broadcast
      - a virtual point is published direction_point_distance metres
        from the camera along the camera-to-marker ray

    Near markers (<= transform_range_threshold):
      - frame-to-frame jumps are checked
      - a pose must be stable for N consecutive paired frames
      - only then is the validated pose published and its TF broadcast
    """

    def __init__(self):
        super().__init__('aruco_pose_validator')

        # --------------------------------------------------
        # PARAMETERS
        # --------------------------------------------------
        self.declare_parameter('input_poses_topic', '/aruco/poses')
        self.declare_parameter('input_ids_topic', '/aruco/ids')

        self.declare_parameter(
            'validated_poses_topic', '/aruco/validated_poses')
        self.declare_parameter(
            'validated_ids_topic', '/aruco/validated_ids')

        self.declare_parameter(
            'directions_topic', '/aruco/directions')
        self.declare_parameter(
            'direction_ids_topic', '/aruco/direction_ids')

        self.declare_parameter('transform_range_threshold', 3.0)
        self.declare_parameter('direction_point_distance', 2.0)

        self.declare_parameter('stable_position_threshold', 0.05)
        self.declare_parameter('stable_orientation_threshold_deg', 10.0)
        self.declare_parameter('stable_frames_required', 5)
        self.declare_parameter('pose_smoothing_alpha', 0.30)

        self.declare_parameter('marker_frame_prefix', 'aruco_')

        self.input_poses_topic = str(
            self.get_parameter('input_poses_topic').value)
        self.input_ids_topic = str(
            self.get_parameter('input_ids_topic').value)

        self.transform_range_threshold = float(
            self.get_parameter('transform_range_threshold').value)
        self.direction_point_distance = float(
            self.get_parameter('direction_point_distance').value)

        self.stable_position_threshold = float(
            self.get_parameter('stable_position_threshold').value)
        self.stable_orientation_threshold_deg = float(
            self.get_parameter(
                'stable_orientation_threshold_deg').value)
        self.stable_orientation_threshold_rad = math.radians(
            self.stable_orientation_threshold_deg)

        self.stable_frames_required = max(
            1,
            int(self.get_parameter('stable_frames_required').value)
        )
        self.pose_smoothing_alpha = float(
            self.get_parameter('pose_smoothing_alpha').value)
        self.marker_frame_prefix = str(
            self.get_parameter('marker_frame_prefix').value)

        self._validate_parameters()

        # --------------------------------------------------
        # INPUT PAIR QUEUES
        # --------------------------------------------------
        # aruco.py publishes PoseArray and Int32MultiArray back-to-back
        # once per image callback. Int32MultiArray has no Header, so it
        # cannot be time-synchronized with PoseArray. FIFO queues preserve
        # each topic's publication order and pair the corresponding arrays.
        self.pose_queue = deque()
        self.ids_queue = deque()
        self.max_pending_pairs = 20

        self.pair_index = 0
        self.pose_tracks = {}

        # --------------------------------------------------
        # SUBSCRIBERS
        # --------------------------------------------------
        self.pose_sub = self.create_subscription(
            PoseArray,
            self.input_poses_topic,
            self.pose_callback,
            10
        )

        self.ids_sub = self.create_subscription(
            Int32MultiArray,
            self.input_ids_topic,
            self.ids_callback,
            10
        )

        # --------------------------------------------------
        # PUBLISHERS
        # --------------------------------------------------
        self.validated_pose_pub = self.create_publisher(
            PoseArray,
            str(self.get_parameter('validated_poses_topic').value),
            10
        )

        self.validated_ids_pub = self.create_publisher(
            Int32MultiArray,
            str(self.get_parameter('validated_ids_topic').value),
            10
        )

        self.direction_pub = self.create_publisher(
            PoseArray,
            str(self.get_parameter('directions_topic').value),
            10
        )

        self.direction_ids_pub = self.create_publisher(
            Int32MultiArray,
            str(self.get_parameter('direction_ids_topic').value),
            10
        )

        # Only stable, in-range poses are broadcast as marker TF.
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            'ArUco pose validator started | '
            f'range threshold={self.transform_range_threshold:.2f} m | '
            f'direction point={self.direction_point_distance:.2f} m | '
            f'stable frames={self.stable_frames_required}'
        )

    # ==================================================
    # PARAMETER VALIDATION
    # ==================================================

    def _validate_parameters(self):
        if self.transform_range_threshold <= 0.0:
            raise ValueError(
                'transform_range_threshold must be positive')

        if self.direction_point_distance <= 0.0:
            raise ValueError(
                'direction_point_distance must be positive')

        if self.stable_position_threshold <= 0.0:
            raise ValueError(
                'stable_position_threshold must be positive')

        if not (0.0 < self.stable_orientation_threshold_deg <= 180.0):
            raise ValueError(
                'stable_orientation_threshold_deg must be in (0, 180]')

        if not (0.0 < self.pose_smoothing_alpha <= 1.0):
            raise ValueError(
                'pose_smoothing_alpha must be in (0, 1]')

    # ==================================================
    # INPUT CALLBACKS AND PAIRING
    # ==================================================

    def pose_callback(self, msg):
        if len(self.pose_queue) >= self.max_pending_pairs:
            self.reset_pending_pairs(
                'Pose queue overflow; discarding pending pose/ID pairs')
        self.pose_queue.append(msg)
        self.try_process_pairs()

    def ids_callback(self, msg):
        if len(self.ids_queue) >= self.max_pending_pairs:
            self.reset_pending_pairs(
                'ID queue overflow; discarding pending pose/ID pairs')
        self.ids_queue.append(msg)
        self.try_process_pairs()

    def reset_pending_pairs(self, reason):
        self.get_logger().warning(reason)
        self.pose_queue.clear()
        self.ids_queue.clear()
        self.pose_tracks.clear()

    def try_process_pairs(self):
        # Each source topic is delivered in order. Pairing FIFO queues avoids
        # losing alignment if one topic's callback arrives later than the
        # other topic's callback.
        while self.pose_queue and self.ids_queue:
            poses_msg = self.pose_queue.popleft()
            ids_msg = self.ids_queue.popleft()

            if len(poses_msg.poses) != len(ids_msg.data):
                self.get_logger().warning(
                    'Pose/ID array length mismatch: '
                    f'{len(poses_msg.poses)} poses vs {len(ids_msg.data)} IDs. '
                    'Dropping this pair and resetting stability tracks.'
                )
                self.pose_tracks.clear()
                continue

            self.process_pair(poses_msg, ids_msg.data)

    # ==================================================
    # QUATERNION HELPERS
    # ==================================================

    @staticmethod
    def normalize_quaternion(quaternion):
        q = np.asarray(quaternion, dtype=np.float64).reshape(4)
        if not np.all(np.isfinite(q)):
            return None

        norm = float(np.linalg.norm(q))
        if norm < 1e-12:
            return None

        return q / norm

    @staticmethod
    def orientation_difference(q1, q2):
        """
        Return the shortest angular difference in radians.
        q and -q represent the same rotation, hence abs(dot).
        """
        dot = abs(float(np.dot(q1, q2)))
        dot = float(np.clip(dot, -1.0, 1.0))
        return 2.0 * math.acos(dot)

    @staticmethod
    def write_pose(position, quaternion):
        pose = Pose()
        pose.position.x = float(position[0])
        pose.position.y = float(position[1])
        pose.position.z = float(position[2])

        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        return pose

    # ==================================================
    # CONSECUTIVE-FRAME STABILITY CHECK
    # ==================================================

    def update_stability(self, marker_id, position, quaternion):
        previous = self.pose_tracks.get(marker_id)

        stable_count = 1
        smoothed_position = position.copy()
        smoothed_quaternion = quaternion.copy()

        consecutive = (
            previous is not None and
            previous['last_pair_index'] == self.pair_index - 1
        )

        if consecutive:
            position_jump = float(np.linalg.norm(
                position - previous['last_position']))

            orientation_jump = self.orientation_difference(
                quaternion,
                previous['last_quaternion']
            )

            within_limits = (
                position_jump <= self.stable_position_threshold and
                orientation_jump <= self.stable_orientation_threshold_rad
            )

            if within_limits:
                stable_count = previous['stable_count'] + 1
                alpha = self.pose_smoothing_alpha

                smoothed_position = (
                    (1.0 - alpha) * previous['smoothed_position'] +
                    alpha * position
                )

                # Align quaternion signs before normalized linear blending.
                q_new = quaternion.copy()
                q_previous = previous['smoothed_quaternion'].copy()

                if float(np.dot(q_previous, q_new)) < 0.0:
                    q_new = -q_new

                smoothed_quaternion = (
                    (1.0 - alpha) * q_previous + alpha * q_new
                )
                smoothed_quaternion = self.normalize_quaternion(
                    smoothed_quaternion)

                if smoothed_quaternion is None:
                    smoothed_quaternion = quaternion.copy()

            # A jump over either limit restarts the streak at frame 1.
        else:
            position_jump = float('inf')
            orientation_jump = float('inf')

        self.pose_tracks[marker_id] = {
            'last_pair_index': self.pair_index,
            'last_position': position.copy(),
            'last_quaternion': quaternion.copy(),
            'stable_count': stable_count,
            'smoothed_position': smoothed_position.copy(),
            'smoothed_quaternion': smoothed_quaternion.copy(),
        }

        accepted = stable_count >= self.stable_frames_required

        return (
            accepted,
            smoothed_position,
            smoothed_quaternion,
            stable_count,
            position_jump,
            math.degrees(orientation_jump)
        )

    # ==================================================
    # TF BROADCAST
    # ==================================================

    def broadcast_marker_tf(
        self, marker_id, header, position, quaternion
    ):
        if not header.frame_id:
            self.get_logger().warning(
                'Cannot broadcast ArUco TF: input PoseArray frame_id is empty')
            return

        transform = TransformStamped()
        transform.header.stamp = header.stamp
        transform.header.frame_id = header.frame_id
        transform.child_frame_id = (
            f'{self.marker_frame_prefix}{marker_id}')

        transform.transform.translation.x = float(position[0])
        transform.transform.translation.y = float(position[1])
        transform.transform.translation.z = float(position[2])

        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])

        self.tf_broadcaster.sendTransform(transform)

    # ==================================================
    # MAIN PAIR PROCESSING
    # ==================================================

    def process_pair(self, poses_msg, marker_ids):
        self.pair_index += 1

        validated_poses = PoseArray()
        validated_poses.header = poses_msg.header
        validated_ids = []

        direction_poses = PoseArray()
        direction_poses.header = poses_msg.header
        direction_ids = []

        seen_ids = set()

        for pose, marker_id_value in zip(poses_msg.poses, marker_ids):
            marker_id = int(marker_id_value)
            seen_ids.add(marker_id)

            position = np.array([
                pose.position.x,
                pose.position.y,
                pose.position.z
            ], dtype=np.float64)

            if not np.all(np.isfinite(position)):
                self.pose_tracks.pop(marker_id, None)
                self.get_logger().warning(
                    f'ID={marker_id}: rejecting non-finite position')
                continue

            distance = float(np.linalg.norm(position))

            if distance <= 1e-9:
                self.pose_tracks.pop(marker_id, None)
                self.get_logger().warning(
                    f'ID={marker_id}: rejecting zero-length camera ray')
                continue

            # --------------------------------------------------
            # FAR MARKER: output only a point along its direction ray
            # --------------------------------------------------
            if distance > self.transform_range_threshold:
                self.pose_tracks.pop(marker_id, None)

                direction_position = (
                    position / distance
                ) * self.direction_point_distance

                # This is a virtual point, not a marker orientation.
                identity_quaternion = np.array(
                    [0.0, 0.0, 0.0, 1.0], dtype=np.float64)

                direction_poses.poses.append(
                    self.write_pose(
                        direction_position,
                        identity_quaternion
                    )
                )
                direction_ids.append(marker_id)
                continue

            # --------------------------------------------------
            # NEAR MARKER: check whether its pose jumps between frames
            # --------------------------------------------------
            quaternion = self.normalize_quaternion([
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w
            ])

            if quaternion is None:
                self.pose_tracks.pop(marker_id, None)
                self.get_logger().warning(
                    f'ID={marker_id}: rejecting invalid quaternion')
                continue

            (
                is_stable,
                stable_position,
                stable_quaternion,
                stable_count,
                position_jump,
                orientation_jump_deg
            ) = self.update_stability(
                marker_id,
                position,
                quaternion
            )

            if not is_stable:
                self.get_logger().debug(
                    f'ID={marker_id}: waiting for stable pose '
                    f'{stable_count}/{self.stable_frames_required}; '
                    f'position jump={position_jump:.3f} m, '
                    f'orientation jump={orientation_jump_deg:.2f} deg'
                )
                continue

            validated_poses.poses.append(
                self.write_pose(stable_position, stable_quaternion)
            )
            validated_ids.append(marker_id)

            self.broadcast_marker_tf(
                marker_id,
                poses_msg.header,
                stable_position,
                stable_quaternion
            )

        # If a marker disappears from a frame, it is no longer consecutive.
        # Remove its old streak so that reappearance starts from frame 1.
        for marker_id in list(self.pose_tracks.keys()):
            if marker_id not in seen_ids:
                self.pose_tracks.pop(marker_id, None)

        # Publish outputs every paired frame, including empty arrays.
        self.validated_pose_pub.publish(validated_poses)

        validated_id_msg = Int32MultiArray()
        validated_id_msg.data = validated_ids
        self.validated_ids_pub.publish(validated_id_msg)

        self.direction_pub.publish(direction_poses)

        direction_id_msg = Int32MultiArray()
        direction_id_msg.data = direction_ids
        self.direction_ids_pub.publish(direction_id_msg)


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = ArucoPoseValidator()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        print(f'Fatal ArUco pose validator error: {exc}')
        raise

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
