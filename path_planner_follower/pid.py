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


class PID(Node):
    def __init__(self):
        super().__init__("PID_node")

        self.declare_parameter("waypoint_topic", "pursuitgoal")
        self.declare_parameter("cmd_topic", "cmd_vel")
        self.declare_parameter("lookahead_tolerance", 0.05)
        self.declare_parameter("lookahead_tolerance_help", 0.2)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("max_speed", 0.5)
        self.declare_parameter("tc_topic", "waypoints")
        self.declare_parameter("min_speed", 0.2)
        self.declare_parameter("max_turn_speed", 0.5)

        self.waypoint_topic = self.get_parameter("waypoint_topic").value
        self.cmd_topic = self.get_parameter("cmd_topic").value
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
        self.min_speed = float(self.get_parameter("min_speed").value)
        self.max_turn_speed = float(
            self.get_parameter("max_turn_speed").value
        )

        self.pursuit_vel = Twist()
        self.waypoints = []
        self.tc_waypoints = []
        self.last_waypoints = None
        self.current_idx = 0

        self.kp_ang = 2.0
        self.ki_ang = 10000.0
        self.kd_ang = 0.0

        self.prev_ang_error = 0.0
        self.ang_error_sum = 0.0
        self.prev_time = self.get_clock().now()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.reinit_pub = self.create_publisher(Bool, "control_reinit", 10)
        self.marker_pub = self.create_publisher(
            Marker, "pursuit_debug_point", 10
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

        self.get_logger().info("PID waypoint controller started.")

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
            if param.name == "lookahead_tolerance":
                self.lookahead_tolerance = float(param.value)
            elif param.name == "lookahead_tolerance_help":
                self.lookahead_tolerance_help = float(param.value)
            elif param.name == "max_speed":
                self.max_speed = float(param.value)
            elif param.name == "min_speed":
                self.min_speed = float(param.value)
            elif param.name == "max_turn_speed":
                self.max_turn_speed = float(param.value)

            self.get_logger().info(
                f"Parameter updated: {param.name} = {param.value}"
            )

        return result

    def finish(self):
        """Stop the robot after the final waypoint has been reached."""
        self.stop_robot()
        self.get_logger().info("Final waypoint reached. Stopping.")

        self.waypoints = []
        self.current_idx = 0
        self.reset_pid()

    def waypoint_callback(self, msg):
        """Replace the active path only when new waypoint data is received."""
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
        self.reset_pid()
        self.reinit_control()

        self.get_logger().info(
            f"Received {len(self.waypoints)} new waypoints."
        )

    def tc_points_callback(self, msg):
        """Store the original waypoints used for tolerance selection."""
        if not msg.poses:
            return

        new_waypoints = [
            (pose.position.x, pose.position.y) for pose in msg.poses
        ]

        if new_waypoints != self.tc_waypoints:
            self.tc_waypoints = new_waypoints
            self.get_logger().info(
                f"Received {len(self.tc_waypoints)} new original waypoints."
            )

    def calc_pid_angle(self, local_x, local_y):
        """Calculate angular velocity from the heading error using PID control."""
        error = math.atan2(local_y, local_x)

        now = self.get_clock().now()
        dt = (now - self.prev_time).nanoseconds * 1e-9
        self.prev_time = now

        if dt <= 0.0:
            return 0.0

        self.ang_error_sum += error * dt
        self.ang_error_sum = max(
            min(self.ang_error_sum, 1.0),
            -1.0,
        )

        derivative = (error - self.prev_ang_error) / dt
        self.prev_ang_error = error

        output = (
            self.kp_ang * error
            + self.ki_ang * self.ang_error_sum
            + self.kd_ang * derivative
        )

        return max(min(output, 1.5), -1.5)

    def timer_loop(self):
        if not self.waypoints:
            return

        if self.current_idx >= len(self.waypoints):
            self.finish()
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

        robot_x = transform.transform.translation.x
        robot_y = transform.transform.translation.y
        rotation = transform.transform.rotation
        yaw = self.quaternion_to_yaw(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )

        goal_x, goal_y = self.waypoints[self.current_idx]
        distance = math.hypot(goal_x - robot_x, goal_y - robot_y)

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
                self.finish()
                return

            self.current_idx += 1
            goal_x, goal_y = self.waypoints[self.current_idx]
            self.get_logger().info(
                f"Switching to waypoint {self.current_idx + 1}."
            )

        self.publish_debug_goal_point(goal_x, goal_y)

        dx = goal_x - robot_x
        dy = goal_y - robot_y

        local_x = math.cos(-yaw) * dx - math.sin(-yaw) * dy
        local_y = math.sin(-yaw) * dx + math.cos(-yaw) * dy

        angular_velocity = self.calc_pid_angle(local_x, local_y)
        linear_velocity = self.linear_velocity_from_curvature(
            angular_velocity,
            self.max_turn_speed,
            self.min_speed,
            self.max_speed,
        )

        self.pursuit_vel.angular.z = angular_velocity
        self.pursuit_vel.linear.x = linear_velocity
        self.goal_pub.publish(self.pursuit_vel)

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

        scale = min(abs(angular_velocity) / max_turn_speed, 1.0)
        return max_speed - scale * (max_speed - min_speed)

    @staticmethod
    def is_close_to_any(point, points, tolerance=0.05):
        """Check whether a point matches any reference point within a tolerance."""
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

    def reset_pid(self):
        """Reset the PID history before following a new path."""
        self.prev_ang_error = 0.0
        self.ang_error_sum = 0.0
        self.prev_time = self.get_clock().now()

    def stop_robot(self):
        """Publish a zero velocity command."""
        self.pursuit_vel.linear.x = 0.0
        self.pursuit_vel.angular.z = 0.0
        self.goal_pub.publish(self.pursuit_vel)

    def reinit_control(self):
        """Notify other control nodes that a new path has been loaded."""
        message = Bool()
        message.data = True
        self.reinit_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = PID()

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