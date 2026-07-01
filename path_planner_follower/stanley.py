#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseArray, Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    LookupException,
    TransformListener,
)
from visualization_msgs.msg import Marker


class Stanley(Node):
    def __init__(self):
        super().__init__("Stanley_node")

        self.declare_parameter("waypoint_topic", "pursuitgoal")
        self.declare_parameter("cmd_topic", "cmd_vel")
        self.declare_parameter("wheelbase", 0.63)
        self.declare_parameter("lookahead_tolerance", 0.05)
        self.declare_parameter("lookahead_tolerance_help", 0.2)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("max_speed", 0.5)
        self.declare_parameter("tc_topic", "waypoints")
        self.declare_parameter("heading_err_gain", 1.0)
        self.declare_parameter("cross_track_err_gain", 1.0)
        self.declare_parameter("pursuit_gain", 0.5)
        self.declare_parameter("min_speed", 0.2)
        self.declare_parameter("max_turn_speed", 0.5)
        self.declare_parameter("tc_visit_tolerance", 0.05)

        self.waypoint_topic = self.get_parameter("waypoint_topic").value
        self.cmd_topic = self.get_parameter("cmd_topic").value
        self.wheelbase = float(self.get_parameter("wheelbase").value)
        self.lookahead_tolerance = float(
            self.get_parameter("lookahead_tolerance").value
        )
        self.lookahead_tolerance_help = float(
            self.get_parameter("lookahead_tolerance_help").value
        )
        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.tc_topic = self.get_parameter("tc_topic").value
        self.heading_err_gain = float(
            self.get_parameter("heading_err_gain").value
        )
        self.cross_track_err_gain = float(
            self.get_parameter("cross_track_err_gain").value
        )
        self.pursuit_gain = float(
            self.get_parameter("pursuit_gain").value
        )
        self.min_speed = float(self.get_parameter("min_speed").value)
        self.max_turn_speed = float(
            self.get_parameter("max_turn_speed").value
        )
        self.tc_visit_tolerance = float(
            self.get_parameter("tc_visit_tolerance").value
        )

        self.pursuit_vel = Twist()
        self.waypoints = []
        self.tc_waypoints = []
        self.last_waypoints = None

        self.current_idx = 0
        self.current_tc_idx = 0

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.last_goal_yaw = 0.0
        self.finished = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_pub = self.create_publisher(
            Twist,
            self.cmd_topic,
            10,
        )
        self.reinit_pub = self.create_publisher(
            Bool,
            "control_reinit",
            10,
        )
        self.marker_pub = self.create_publisher(
            Marker,
            "pursuit_debug_point",
            10,
        )

        self.sub_w = self.create_subscription(
            PoseArray,
            self.waypoint_topic,
            self.waypoint_callback,
            10,
        )
        self.sub_tc = self.create_subscription(
            PoseArray,
            self.tc_topic,
            self.tc_points_callback,
            10,
        )

        self.timer = self.create_timer(0.05, self.timer_loop)
        self.add_on_set_parameters_callback(self.parameters_callback)

        self.get_logger().info("Stanley waypoint controller started.")

    def publish_debug_goal_point(self, point_x, point_y):
        """Publish the currently selected waypoint as a red RViz marker."""
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goal_debug"
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = point_x
        marker.pose.position.y = point_y
        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2

        marker.color.r = 1.0
        marker.color.a = 1.0

        self.marker_pub.publish(marker)

    def parameters_callback(self, params):
        """Apply supported runtime parameter updates."""
        result = SetParametersResult(successful=True)

        for param in params:
            if param.name == "wheelbase":
                self.wheelbase = float(param.value)
            elif param.name == "lookahead_tolerance":
                self.lookahead_tolerance = float(param.value)
            elif param.name == "lookahead_tolerance_help":
                self.lookahead_tolerance_help = float(param.value)
            elif param.name == "max_speed":
                self.max_speed = float(param.value)
            elif param.name == "min_speed":
                self.min_speed = float(param.value)
            elif param.name == "max_turn_speed":
                self.max_turn_speed = float(param.value)
            elif param.name == "heading_err_gain":
                self.heading_err_gain = float(param.value)
            elif param.name == "cross_track_err_gain":
                self.cross_track_err_gain = float(param.value)
            elif param.name == "pursuit_gain":
                self.pursuit_gain = float(param.value)
            elif param.name == "tc_visit_tolerance":
                self.tc_visit_tolerance = float(param.value)

            self.get_logger().info(
                f"Parameter updated: {param.name} = {param.value}"
            )

        return result

    def finish(self, reason="Stopping."):
        """Stop the controller and clear the active pursuit path."""
        self.stop_robot()
        self.get_logger().info(reason)

        self.waypoints = []
        self.current_idx = 0
        self.finished = True

    def stop_robot(self):
        """Publish a zero velocity command."""
        self.pursuit_vel.linear.x = 0.0
        self.pursuit_vel.angular.z = 0.0
        self.goal_pub.publish(self.pursuit_vel)

    def waypoint_callback(self, msg):
        """Replace the active pursuit path only when its data changes."""
        if not msg.poses:
            return

        new_waypoints = [
            (pose.position.x, pose.position.y) for pose in msg.poses
        ]

        if new_waypoints == self.last_waypoints:
            return

        self.waypoints = new_waypoints
        self.last_waypoints = list(new_waypoints)
        self.current_idx = 0
        self.current_tc_idx = 0
        self.last_goal_yaw = 0.0
        self.finished = False

        self.reinit_control()
        self.get_logger().info(
            f"Received {len(self.waypoints)} new pursuit waypoints."
        )

    def tc_points_callback(self, msg):
        """Store the ordered original waypoints used for progress tracking."""
        if not msg.poses:
            return

        new_waypoints = [
            (pose.position.x, pose.position.y) for pose in msg.poses
        ]

        if new_waypoints == self.tc_waypoints:
            return

        self.tc_waypoints = new_waypoints
        self.current_tc_idx = 0
        self.finished = False

        self.get_logger().info(
            f"Received {len(self.tc_waypoints)} new original waypoints."
        )

    def calc_stanley(self, goal_x, goal_y, goal_yaw):
        """Combine pursuit, cross-track, and heading-error corrections."""
        alpha = math.atan2(goal_y, goal_x)
        lookahead_distance = math.hypot(goal_x, goal_y)

        pursuit_steering_angle = math.atan2(
            2.0 * self.wheelbase * math.sin(alpha),
            lookahead_distance,
        )

        reference_speed = 0.5
        cross_track_angle = math.atan2(
            self.cross_track_err_gain * goal_y,
            reference_speed,
        )

        pursuit_error = self.pursuit_gain * pursuit_steering_angle
        cross_track_error = (
            self.cross_track_err_gain * cross_track_angle
        )
        heading_error = self.heading_err_gain * goal_yaw

        self.get_logger().info(
            f"Pursuit: {pursuit_error:.2f}, "
            f"cross-track: {cross_track_error:.2f}, "
            f"heading: {heading_error:.2f}"
        )

        return pursuit_error + cross_track_error + heading_error

    def timer_loop(self):
        if self.finished:
            self.stop_robot()
            return

        if not self.waypoints:
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
            )
        except (
            LookupException,
            ConnectivityException,
            ExtrapolationException,
        ):
            self.get_logger().warn("TF transform is not available yet.")
            return

        self.robot_x = transform.transform.translation.x
        self.robot_y = transform.transform.translation.y

        rotation = transform.transform.rotation
        robot_yaw = self.quaternion_to_yaw(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )

        if self.update_tc_progress():
            self.finish(
                "All original waypoints were visited. Stopping immediately."
            )
            return

        if self.current_idx >= len(self.waypoints):
            self.finish("Final pursuit waypoint reached. Stopping.")
            return

        goal_x, goal_y = self.waypoints[self.current_idx]
        distance = math.hypot(
            goal_x - self.robot_x,
            goal_y - self.robot_y,
        )

        if self.is_close_to_any(
            self.waypoints[self.current_idx],
            self.tc_waypoints,
            tolerance=0.05,
        ):
            waypoint_tolerance = self.lookahead_tolerance
        else:
            waypoint_tolerance = self.lookahead_tolerance_help

        if distance < waypoint_tolerance:
            if self.current_idx == len(self.waypoints) - 1:
                self.finish("Final pursuit waypoint reached. Stopping.")
                return

            self.current_idx += 1
            goal_x, goal_y = self.waypoints[self.current_idx]

            self.get_logger().info(
                f"Switching to pursuit waypoint {self.current_idx + 1}."
            )

        self.publish_debug_goal_point(goal_x, goal_y)

        dx = goal_x - self.robot_x
        dy = goal_y - self.robot_y

        local_x = math.cos(-robot_yaw) * dx - math.sin(-robot_yaw) * dy
        local_y = math.sin(-robot_yaw) * dx + math.cos(-robot_yaw) * dy

        goal_yaw = self.calculate_heading_error(
            goal_x,
            goal_y,
            robot_yaw,
        )

        angular_velocity = self.calc_stanley(
            local_x,
            local_y,
            goal_yaw,
        )
        linear_velocity = self.linear_velocity_from_curvature(
            angular_velocity,
            self.max_turn_speed,
            self.min_speed,
            self.max_speed,
        )

        self.pursuit_vel.angular.z = angular_velocity
        self.pursuit_vel.linear.x = linear_velocity
        self.goal_pub.publish(self.pursuit_vel)

    def calculate_heading_error(self, goal_x, goal_y, robot_yaw):
        """Calculate the wrapped heading error of the active path segment."""
        if self.current_idx >= len(self.waypoints) - 1:
            return self.last_goal_yaw

        next_x, next_y = self.waypoints[self.current_idx + 1]
        path_yaw = math.atan2(
            next_y - goal_y,
            next_x - goal_x,
        )

        raw_error = path_yaw - robot_yaw
        self.last_goal_yaw = math.atan2(
            math.sin(raw_error),
            math.cos(raw_error),
        )
        return self.last_goal_yaw

    def update_tc_progress(self):
        """Advance through the original waypoints in their published order."""
        if not self.tc_waypoints:
            return False

        if self.current_tc_idx >= len(self.tc_waypoints):
            return True

        tc_x, tc_y = self.tc_waypoints[self.current_tc_idx]
        distance = math.hypot(
            tc_x - self.robot_x,
            tc_y - self.robot_y,
        )

        if distance >= self.tc_visit_tolerance:
            return False

        self.get_logger().info(
            f"Visited original waypoint "
            f"{self.current_tc_idx + 1}/{len(self.tc_waypoints)}."
        )
        self.current_tc_idx += 1

        return self.current_tc_idx >= len(self.tc_waypoints)

    @staticmethod
    def linear_velocity_from_curvature(
        angular_velocity,
        max_turn_speed,
        min_speed,
        max_speed,
    ):
        """Reduce linear speed as the absolute angular velocity increases."""
        if max_turn_speed <= 0.0:
            return min_speed

        scale = min(
            abs(angular_velocity) / max_turn_speed,
            1.0,
        )
        return max_speed - scale * (max_speed - min_speed)

    @staticmethod
    def is_close_to_any(point, points, tolerance=0.05):
        """Check whether a point matches a reference point within a tolerance."""
        x, y = point
        return any(
            math.hypot(x - px, y - py) < tolerance
            for px, py in points
        )

    @staticmethod
    def quaternion_to_yaw(x, y, z, w):
        """Convert a quaternion to a planar yaw angle."""
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def reinit_control(self):
        """Notify other control nodes that a new path has been loaded."""
        message = Bool()
        message.data = True
        self.reinit_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = Stanley()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()