#!/usr/bin/env python3
import math

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.node import Node
from scipy.interpolate import splev, splprep
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformException
from visualization_msgs.msg import Marker


class PoseArraySorter(Node):
    def __init__(self):
        super().__init__('pose_array_sorter')

        self.subscription = self.create_subscription(
            PoseArray,
            'waypoints',
            self.pose_callback,
            10
        )
        self.publisher = self.create_publisher(PoseArray, 'pursuitgoal', 10)
        self.spline_publisher = self.create_publisher(PoseArray, 'spline_points', 10)
        self.marker_pub = self.create_publisher(Marker, 'spline_markers22', 10)
        self.interp_marker_pub = self.create_publisher(Marker, 'interp_marker', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.spline_threshold = 1.5

        # Controls the target spacing, minimum resolution, and internal arc-length sampling of splines.
        self.declare_parameter('spline_point_distance', 0.05)
        self.declare_parameter('min_spline_points', 40)
        self.declare_parameter('spline_fine_samples', 500)

        self.last_msg = None
        self.pending_msg = None
        self.retry_timer = self.create_timer(0.2, self.retry_pending_msg)
        self.poses = []
        self.all_spline_poses = []
        self.wheelbase = 0.63

        self.pose_calc_start = Pose()
        self.pose_calc_mid = Pose()
        self.pose_calc_end = Pose()

    def distance(self, p1: Pose, p2: Pose) -> float:
        return math.dist(
            [p1.position.x, p1.position.y],
            [p2.position.x, p2.position.y]
        )

    def quaternion_to_yaw(self, q):
        return math.atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * (q.z * q.z))

    def yaw_to_quaternion(self, yaw):
        q = Pose().orientation
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    def get_robot_pose(self) -> Pose:
        try:
            transform: TransformStamped = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time()
            )
            pose = Pose()
            pose.position.x = transform.transform.translation.x
            pose.position.y = transform.transform.translation.y
            pose.position.z = transform.transform.translation.z
            pose.orientation = transform.transform.rotation
            return pose
        except TransformException as ex:
            self.get_logger().warn(f'Could not get transform: {ex}')
            return None

    def _get_spline_target_lengths(self, total_length: float) -> np.ndarray:
        """
        Return the arc-length positions at which spline points are generated.

        The nominal spacing is defined by spline_point_distance. If this would
        produce too few points, min_spline_points is used to increase the
        spline resolution.
        """
        min_points = max(int(self.get_parameter('min_spline_points').value), 2)
        point_distance = self._get_spline_point_distance()

        target_lengths = np.arange(0.0, total_length, point_distance)

        # Always include the endpoint.
        if len(target_lengths) == 0 or target_lengths[-1] < total_length:
            target_lengths = np.append(target_lengths, total_length)

        # Preserve a minimum resolution even for short splines.
        if len(target_lengths) < min_points:
            target_lengths = np.linspace(0.0, total_length, min_points)

        return target_lengths

    def _get_spline_point_distance(self) -> float:
        """Return the shared spacing used for spline and section auxiliary points."""
        point_distance = float(self.get_parameter('spline_point_distance').value)

        if point_distance <= 0.0:
            self.get_logger().warn(
                'spline_point_distance <= 0; using the fallback value of 0.10 m'
            )
            point_distance = 0.10

        return point_distance

    def _make_linear_auxiliary_pose(
        self,
        p_start: Pose,
        p_end: Pose,
        ratio: float,
        yaw: float
    ) -> Pose:
        """
        Create an auxiliary pose by linear interpolation within a waypoint section.

        Auxiliary poses are published and visualized as spline points.
        """
        pose = Pose()
        pose.position.x = p_start.position.x + (
            p_end.position.x - p_start.position.x
        ) * ratio
        pose.position.y = p_start.position.y + (
            p_end.position.y - p_start.position.y
        ) * ratio
        pose.position.z = p_start.position.z + (
            p_end.position.z - p_start.position.z
        ) * ratio
        pose.orientation = self.yaw_to_quaternion(yaw)
        return pose

    def _generate_section_auxiliary_points(
        self,
        p_start: Pose,
        p_end: Pose
    ) -> list:
        """
        Generate intermediate points between two original waypoints in one section.

        Only interior points are returned. Their spacing is controlled by the
        same spline_point_distance parameter that is used for spline sampling.
        """
        total_length = self.distance(p_start, p_end)
        if total_length <= 0.0:
            return []

        point_distance = self._get_spline_point_distance()

        # Exclude the original endpoints to avoid duplicates in the final path.
        target_lengths = np.arange(point_distance, total_length, point_distance)
        if len(target_lengths) == 0:
            return []

        yaw = math.atan2(
            p_end.position.y - p_start.position.y,
            p_end.position.x - p_start.position.x
        )

        auxiliary_points = []
        for target_length in target_lengths:
            ratio = float(target_length / total_length)
            auxiliary_points.append(
                self._make_linear_auxiliary_pose(p_start, p_end, ratio, yaw)
            )

        return auxiliary_points

    def _append_section_with_auxiliary_points(
        self,
        target_path: list,
        section: list
    ):
        """
        Append a waypoint section to the final path and densify each segment.

        Generated auxiliary points are also added to all_spline_poses so they
        appear on the spline topic and in the spline marker visualization.
        """
        if not section:
            return

        target_path.append(section[0])

        for i in range(len(section) - 1):
            p_start = section[i]
            p_end = section[i + 1]

            auxiliary_points = self._generate_section_auxiliary_points(
                p_start,
                p_end
            )
            target_path.extend(auxiliary_points)
            self.all_spline_poses.extend(auxiliary_points)
            target_path.append(p_end)

    def _generate_spline(self, x, y, z):
        """Generate approximately arc-length-uniform poses along a cubic spline."""
        tck, _ = splprep([x, y], s=0, k=3)
        fine_samples = max(
            int(self.get_parameter('spline_fine_samples').value),
            50
        )
        u_fine = np.linspace(0, 1, fine_samples)
        x_fine, y_fine = splev(u_fine, tck)

        distances = np.sqrt(np.diff(x_fine) ** 2 + np.diff(y_fine) ** 2)
        cumulative_length = np.insert(np.cumsum(distances), 0, 0.0)
        total_length = cumulative_length[-1] if len(cumulative_length) > 0 else 0.0

        if total_length == 0:
            return []

        target_lengths = self._get_spline_target_lengths(total_length)
        u_uniform = np.interp(target_lengths, cumulative_length, u_fine)

        x_uniform, y_uniform = splev(u_uniform, tck)
        dx_uniform, dy_uniform = splev(u_uniform, tck, der=1)

        spline_poses = []
        for x_value, y_value, dx, dy in zip(
            x_uniform,
            y_uniform,
            dx_uniform,
            dy_uniform
        ):
            pose = Pose()
            pose.position.x = x_value
            pose.position.y = y_value
            pose.position.z = z
            pose.orientation = self.yaw_to_quaternion(math.atan2(dy, dx))
            spline_poses.append(pose)

        # Remove points that overlap the protected regions around the control waypoints.
        for i in range(len(spline_poses) - 1, -1, -1):
            reaches_end_region = self.distance(
                self.pose_calc_end,
                spline_poses[i]
            ) <= self.distance(self.pose_calc_mid, self.pose_calc_end)
            overlaps_start = self.distance(
                self.pose_calc_start,
                spline_poses[i]
            ) <= self.wheelbase
            overlaps_middle = self.distance(
                self.pose_calc_mid,
                spline_poses[i]
            ) <= self.wheelbase

            if reaches_end_region or overlaps_start or overlaps_middle:
                del spline_poses[i]

        if not spline_poses:
            self.get_logger().warn('All spline points were deleted')
            return []

        self.get_logger().info(f'Spline before deletion: {len(x_uniform)}')
        self.get_logger().info(f'Spline after deletion: {len(spline_poses)}')

        return spline_poses

    def insert_spline_first(self, p0: Pose, p1: Pose, p2: Pose) -> list:
        """Generate the orientation-aware spline from the robot to the first section."""
        yaw0 = self.quaternion_to_yaw(p0.orientation)
        forward_dist = 0.5
        p0_corrected_x = p0.position.x + math.cos(yaw0) * forward_dist
        p0_corrected_y = p0.position.y + math.sin(yaw0) * forward_dist

        x = [p0.position.x, p0_corrected_x, p1.position.x, p2.position.x]
        y = [p0.position.y, p0_corrected_y, p1.position.y, p2.position.y]

        self.pose_calc_start.position.x = p0.position.x
        self.pose_calc_start.position.y = p0.position.y
        self.pose_calc_mid.position.x = p1.position.x
        self.pose_calc_mid.position.y = p1.position.y
        self.pose_calc_end.position.x = p2.position.x
        self.pose_calc_end.position.y = p2.position.y

        return self._generate_spline(x, y, p1.position.z)

    def insert_spline_normal(
        self,
        p0: Pose,
        p1: Pose,
        p2: Pose,
        help_ori: Pose
    ) -> list:
        """Generate a spline transition between two ordered waypoint sections."""
        yaw0 = math.atan2(
            p0.position.y - help_ori.position.y,
            p0.position.x - help_ori.position.x
        )
        yaw1 = math.atan2(
            p1.position.y - p2.position.y,
            p1.position.x - p2.position.x
        )

        forward_dist = self.distance(p0, p1) / 2 + self.wheelbase * 1.5
        theta = self.angle_from_poses(help_ori, p0, p1)

        distance_between_sections = self.distance(p0, p1)
        reference_distance = self.wheelbase * 2.0
        normalized_angle = 1 + (theta - 90) * 4 / 90
        distance_gain = reference_distance / (distance_between_sections + 1e-6)
        distance_gain = min(distance_gain, 2.0)
        normalization = max(normalized_angle * distance_gain, 1.0)

        self.get_logger().info(f'Theta: {theta}')
        self.get_logger().info(f'Normalization: {normalization}')

        forward_dist += self.wheelbase * normalization

        end_corrected_x = p1.position.x + math.cos(yaw1) * (forward_dist / 2.0)
        end_corrected_y = p1.position.y + math.sin(yaw1) * (forward_dist / 2.0)

        side_decision = self.same_side_of_line(p0, p1, p2, help_ori)

        if side_decision == 1:
            self.get_logger().warn('Side decision: 1')
            p0_corrected_x, p0_corrected_y = self.calc_mid_lead(
                p0,
                p1,
                p2,
                forward_dist,
                False
            )
            x = [p0.position.x, p0_corrected_x, end_corrected_x, p1.position.x]
            y = [p0.position.y, p0_corrected_y, end_corrected_y, p1.position.y]

        elif side_decision == 0:
            start_corrected_x = p0.position.x + math.cos(yaw0) * (forward_dist / 2.0)
            start_corrected_y = p0.position.y + math.sin(yaw0) * (forward_dist / 2.0)

            p0_corrected_x, p0_corrected_y = self.calc_mid_lead(
                help_ori,
                p1,
                p0,
                forward_dist * 2,
                True
            )
            x = [start_corrected_x, p0_corrected_x, end_corrected_x, p1.position.x]
            y = [start_corrected_y, p0_corrected_y, end_corrected_y, p1.position.y]

            pose = Pose()
            pose.position.x = start_corrected_x
            pose.position.y = start_corrected_y
            self.poses.append(pose)

        else:
            self.get_logger().warn('Side decision: -1')
            end_corrected_x = p1.position.x + math.cos(yaw1) * (forward_dist / 10.0)
            end_corrected_y = p1.position.y + math.sin(yaw1) * (forward_dist / 10.0)

            p0_corrected_x, p0_corrected_y = self.calc_mid_lead(
                p0,
                p1,
                help_ori,
                forward_dist / 10.0,
                False
            )
            x = [p0.position.x, p0_corrected_x, end_corrected_x, p1.position.x]
            y = [p0.position.y, p0_corrected_y, end_corrected_y, p1.position.y]

        pose_mid = Pose()
        pose_mid.position.x = p0_corrected_x
        pose_mid.position.y = p0_corrected_y
        self.poses.append(pose_mid)

        start_pose = Pose()
        start_pose.position.x = p0.position.x
        start_pose.position.y = p0.position.y
        self.poses.append(start_pose)

        end_control_pose = Pose()
        end_control_pose.position.x = x[2]
        end_control_pose.position.y = y[2]
        self.poses.append(end_control_pose)

        self.publish_interp_point_markers(self.poses)

        self.pose_calc_start.position.x = p0.position.x
        self.pose_calc_start.position.y = p0.position.y
        self.pose_calc_mid.position.x = p1.position.x
        self.pose_calc_mid.position.y = p1.position.y
        self.pose_calc_end.position.x = p2.position.x
        self.pose_calc_end.position.y = p2.position.y

        return self._generate_spline(x, y, p1.position.z)

    def publish_interp_point_markers(
        self,
        spline_poses: list,
        frame_id='map',
        red=1.0,
        green=0.0,
        blue=1.0,
        size=1.0
    ):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'interp_points'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.color = ColorRGBA(r=red, g=green, b=blue, a=size)
        marker.points = [pose.position for pose in spline_poses]
        self.interp_marker_pub.publish(marker)

    def publish_spline_markers(self, spline_poses: list, frame_id='map'):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'spline_points'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
        marker.points = [pose.position for pose in spline_poses]
        self.marker_pub.publish(marker)

    def angle_from_poses(self, point_a, point_b, point_c):
        vector_1 = np.array([
            point_a.position.x - point_b.position.x,
            point_a.position.y - point_b.position.y
        ])
        vector_2 = np.array([
            point_c.position.x - point_b.position.x,
            point_c.position.y - point_b.position.y
        ])

        norm_1 = np.linalg.norm(vector_1)
        norm_2 = np.linalg.norm(vector_2)

        if norm_1 == 0 or norm_2 == 0:
            return 0.0

        cosine = float(np.dot(vector_1, vector_2) / (norm_1 * norm_2))
        cosine = max(-1.0, min(1.0, cosine))

        return abs(np.rad2deg(math.acos(cosine)))

    def angle_between(self, vector_1, vector_2):
        dot_product = vector_1[0] * vector_2[0] + vector_1[1] * vector_2[1]
        norm_1 = math.hypot(vector_1[0], vector_1[1])
        norm_2 = math.hypot(vector_2[0], vector_2[1])

        if norm_1 == 0 or norm_2 == 0:
            return 180

        cosine = dot_product / (norm_1 * norm_2)
        cosine = max(min(cosine, 1), -1)

        return math.degrees(math.acos(cosine))

    def point_ordering(self, poses_list, robot_pose):
        best_paths = []
        best_path = []

        while poses_list:
            if not best_paths:
                start = min(
                    poses_list,
                    key=lambda pose: self.distance(pose, robot_pose)
                )
            else:
                start = min(
                    poses_list,
                    key=lambda pose: self.distance(pose, best_paths[-1][-1])
                )

            poses_list.remove(start)
            poses_list.insert(0, start)

            new_line = self.find_path(poses_list)
            best_paths.append(new_line)

            for pose in new_line:
                if pose in poses_list:
                    poses_list.remove(pose)

        # Densify each ordered section before generating transitions between sections.
        for i in range(len(best_paths) - 1):
            self._append_section_with_auxiliary_points(best_path, best_paths[i])

            if len(best_paths[i]) >= 2 and len(best_paths[i + 1]) >= 2:
                spline = self.insert_spline_normal(
                    best_paths[i][-1],
                    best_paths[i + 1][0],
                    best_paths[i + 1][1],
                    best_paths[i][-2]
                )
                best_path.extend(spline)
                self.all_spline_poses.extend(spline)
            else:
                self.get_logger().warn(
                    'Not enough points to generate a spline between sections'
                )

        if best_paths:
            self._append_section_with_auxiliary_points(best_path, best_paths[-1])

        return best_path

    def calc_mid_lead(
        self,
        pose1: Pose,
        pose2: Pose,
        pose3: Pose,
        distance: float,
        same_side: bool
    ) -> tuple[float, float]:
        """
        Offset the midpoint of pose1-pose2 along its normal vector.

        The normal direction is selected relative to pose3. The generated point
        can be placed either on the same side as pose3 or on the opposite side.
        """
        x1, y1 = pose1.position.x, pose1.position.y
        x2, y2 = pose2.position.x, pose2.position.y
        x3, y3 = pose3.position.x, pose3.position.y

        midpoint_x = (x1 + x2) / 2.0
        midpoint_y = (y1 + y2) / 2.0

        direction_x = x2 - x1
        direction_y = y2 - y1

        if math.hypot(direction_x, direction_y) == 0:
            raise ValueError('pose1 and pose2 must not be identical')

        normal_x = -direction_y
        normal_y = direction_x
        normal_length = math.hypot(normal_x, normal_y)
        normal_x /= normal_length
        normal_y /= normal_length

        relative_x = x3 - midpoint_x
        relative_y = y3 - midpoint_y
        dot_product = normal_x * relative_x + normal_y * relative_y

        if same_side:
            if dot_product < 0:
                normal_x = -normal_x
                normal_y = -normal_y
        elif dot_product > 0:
            normal_x = -normal_x
            normal_y = -normal_y

        return (
            midpoint_x + distance * normal_x,
            midpoint_y + distance * normal_y
        )

    def same_side_of_line(
        self,
        p1: Pose,
        p2: Pose,
        p3: Pose,
        p4: Pose
    ) -> int:
        """
        Determine whether p3 and p4 are on the same side of the p1-p2 line.

        Returns 1 for the same side, -1 for opposite sides, and 0 if either
        point lies on the line.
        """
        line_x = p2.position.x - p1.position.x
        line_y = p2.position.y - p1.position.y

        p3_x = p3.position.x - p1.position.x
        p3_y = p3.position.y - p1.position.y
        cross_3 = line_x * p3_y - line_y * p3_x

        p4_x = p4.position.x - p1.position.x
        p4_y = p4.position.y - p1.position.y
        cross_4 = line_x * p4_y - line_y * p4_x

        if cross_3 == 0 or cross_4 == 0:
            return 0
        if cross_3 * cross_4 > 0:
            return 1
        return -1

    def find_path(self, poses, tolerance=10):
        start = poses[0]
        if len(poses) == 1:
            return [start]

        best_path = []
        nearest = sorted(
            poses[1:],
            key=lambda pose: self.distance(start, pose)
        )[:5]

        for first in nearest:
            path = [start, first]
            remaining = poses.copy()
            remaining.remove(start)
            remaining.remove(first)

            while True:
                previous = path[-2]
                current = path[-1]
                direction = (
                    current.position.x - previous.position.x,
                    current.position.y - previous.position.y
                )

                candidates = []
                for pose in remaining:
                    vector = (
                        pose.position.x - current.position.x,
                        pose.position.y - current.position.y
                    )
                    if self.angle_between(direction, vector) <= tolerance:
                        candidates.append(pose)

                if not candidates:
                    break

                next_pose = min(
                    candidates,
                    key=lambda pose: self.distance(current, pose)
                )
                path.append(next_pose)
                remaining.remove(next_pose)

            if len(path) > len(best_path):
                best_path = path

        return best_path

    def retry_pending_msg(self):
        if self.pending_msg is not None:
            self.pose_callback(self.pending_msg, retry=True)

    def pose_callback(self, msg: PoseArray, retry=False):
        if not retry:
            if self.last_msg is not None and self.last_msg == msg:
                return
            self.last_msg = msg
            self.pending_msg = msg

        poses = list(msg.poses)
        if not poses:
            return

        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            self.get_logger().warn('Robot pose unavailable, retrying sorting')
            return

        # Reset generated points before processing a new waypoint message.
        self.poses = []
        self.all_spline_poses = []

        sorted_list = self.point_ordering(poses, robot_pose)
        final_list = []

        # Generate an orientation-aware transition from the robot to the first section.
        if (
            len(sorted_list) >= 3
            and self.distance(robot_pose, sorted_list[0]) >= self.spline_threshold
        ):
            spline_points = self.insert_spline_first(
                robot_pose,
                sorted_list[0],
                sorted_list[1]
            )
            final_list.extend(spline_points)
            self.all_spline_poses.extend(spline_points)

        final_list.extend(sorted_list)

        output = PoseArray()
        output.header = msg.header
        output.poses = final_list
        self.publisher.publish(output)

        if self.all_spline_poses:
            spline_output = PoseArray()
            spline_output.header = msg.header
            spline_output.poses = self.all_spline_poses
            self.spline_publisher.publish(spline_output)
            self.publish_spline_markers(self.all_spline_poses)

        self.pending_msg = None
        self.get_logger().info(
            f'Published sorted PoseArray with {len(final_list)} poses, '
            f'including {len(self.all_spline_poses)} spline points'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PoseArraySorter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()