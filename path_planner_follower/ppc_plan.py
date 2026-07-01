#!/usr/bin/env python3
import math

import numpy as np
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


class SingleGoalPursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')

        self.declare_parameter('waypoint_topic', 'pursuitgoal')
        self.declare_parameter('cmd_topic', 'cmd_vel')
        self.declare_parameter('wheelbase', 0.63)
        self.declare_parameter('lookahead_tolerance', 0.05)
        self.declare_parameter('lookahead_tolerance_help', 0.2)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('dist_lim', 1.0)
        self.declare_parameter('tc_topic', 'waypoints')
        self.declare_parameter('min_speed', 0.2)
        self.declare_parameter('max_turn_speed', 0.5)

        self.waypoint_topic = self.get_parameter('waypoint_topic').value
        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.lookahead_tolerance = float(
            self.get_parameter('lookahead_tolerance').value
        )
        self.lookahead_tolerance_help = float(
            self.get_parameter('lookahead_tolerance_help').value
        )
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.dist_lim = float(self.get_parameter('dist_lim').value)
        self.tc_topic = self.get_parameter('tc_topic').value
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_turn_speed = float(self.get_parameter('max_turn_speed').value)

        self.pursuit_vel = Twist()
        self.waypoints = []
        self.tc_waypoints = []
        self.last_waypoints = None
        self.current_idx = 0

        self.min_lookahead = 0.5
        self.max_lookahead = 1.0

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.yaw = 0.0
        self.eps = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.reinit_pub = self.create_publisher(Bool, 'control_reinit', 10)
        self.marker_pub = self.create_publisher(
            Marker,
            'pursuit_debug_point',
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

        self.get_logger().info('Pure Pursuit Node started.')

    def publish_debug_goal_point(self, point_x, point_y):
        """Publish the current target waypoint as an RViz marker."""
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'goal_debug'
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
        """Apply supported parameter changes while the node is running."""
        result = SetParametersResult(successful=True)

        for param in params:
            if param.name == 'wheelbase':
                self.wheelbase = float(param.value)
            elif param.name == 'lookahead_tolerance':
                self.lookahead_tolerance = float(param.value)
            elif param.name == 'lookahead_tolerance_help':
                self.lookahead_tolerance_help = float(param.value)
            elif param.name == 'max_speed':
                self.max_speed = float(param.value)
            elif param.name == 'min_speed':
                self.min_speed = float(param.value)
            elif param.name == 'max_turn_speed':
                self.max_turn_speed = float(param.value)

            self.get_logger().info(
                f'Parameter updated: {param.name} = {param.value}'
            )

        return result

    def finish(self):
        """Stop the robot after the final waypoint has been reached."""
        self.pursuit_vel.linear.x = 0.0
        self.pursuit_vel.angular.z = 0.0
        self.goal_pub.publish(self.pursuit_vel)

        self.get_logger().info('Final waypoint reached. Stopping.')

        self.waypoints = []
        self.current_idx = 0

    def waypoint_callback(self, msg):
        """Replace the active path only when new waypoint data arrives."""
        if not msg.poses:
            return

        new_waypoints = [
            (pose.position.x, pose.position.y)
            for pose in msg.poses
        ]

        if new_waypoints == self.last_waypoints:
            return

        self.waypoints = new_waypoints
        self.last_waypoints = list(new_waypoints)
        self.current_idx = 0

        self.get_logger().info(
            f'Received {len(self.waypoints)} new waypoints.'
        )
        self.reinit_control()

    def tc_points_callback(self, msg):
        """Store the original waypoints used for tolerance selection."""
        if not msg.poses:
            return

        new_waypoints = [
            (pose.position.x, pose.position.y)
            for pose in msg.poses
        ]

        if new_waypoints == self.tc_waypoints:
            return

        self.tc_waypoints = new_waypoints
        self.get_logger().info(
            f'Received {len(self.tc_waypoints)} new tc_waypoints.'
        )

    def calc_pursuit_angle(self, goal_x, goal_y):
        """Calculate the steering command for a target in robot coordinates."""
        alpha = math.atan2(goal_y, goal_x)
        raw_distance = math.hypot(goal_x, goal_y)

        if self.dist_lim <= 0.0:
            lookahead_distance = self.min_lookahead
        else:
            lookahead_distance = np.clip(
                self.min_lookahead
                + (self.max_lookahead - self.min_lookahead)
                * (raw_distance / self.dist_lim),
                self.min_lookahead,
                self.max_lookahead,
            )

        return math.atan2(
            2.0 * self.wheelbase * math.sin(alpha),
            lookahead_distance,
        )

    def timer_loop(self):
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
            self.get_logger().warn('TF transform not available yet.')
            return

        self.robot_x = transform.transform.translation.x
        self.robot_y = transform.transform.translation.y

        rotation = transform.transform.rotation
        self.yaw = self.quaternion_to_yaw(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )

        if self.current_idx >= len(self.waypoints):
            self.finish()
            return

        goal_x, goal_y = self.waypoints[self.current_idx]
        self.publish_debug_goal_point(goal_x, goal_y)

        distance_to_goal = math.hypot(
            goal_x - self.robot_x,
            goal_y - self.robot_y,
        )

        # Original waypoints use a tighter tolerance than interpolated points.
        if self.is_close_to_any(
            self.waypoints[self.current_idx],
            self.tc_waypoints,
            tol=0.05,
        ):
            self.eps = self.lookahead_tolerance
        else:
            self.eps = self.lookahead_tolerance_help

        if distance_to_goal < self.eps:
            if self.current_idx == len(self.waypoints) - 1:
                self.finish()
                return

            self.current_idx += 1
            goal_x, goal_y = self.waypoints[self.current_idx]
            self.publish_debug_goal_point(goal_x, goal_y)

        dx = goal_x - self.robot_x
        dy = goal_y - self.robot_y

        local_x = math.cos(-self.yaw) * dx - math.sin(-self.yaw) * dy
        local_y = math.sin(-self.yaw) * dx + math.cos(-self.yaw) * dy

        self.pursuit_vel.angular.z = self.calc_pursuit_angle(local_x, local_y)
        self.pursuit_vel.linear.x = self.linear_velocity_from_curvature(
            self.pursuit_vel.angular.z,
            self.max_turn_speed,
            self.min_speed,
            self.max_speed,
        )

        self.goal_pub.publish(self.pursuit_vel)

    @staticmethod
    def linear_velocity_from_curvature(omega, omega_max, v_min, v_max):
        """Reduce linear velocity as the absolute steering command increases."""
        if omega_max <= 0.0:
            return v_min

        scale = min(abs(omega) / omega_max, 1.0)
        return v_max - scale * (v_max - v_min)

    @staticmethod
    def is_close_to_any(point, points, tol=0.05):
        x, y = point
        return any(
            math.hypot(x - point_x, y - point_y) < tol
            for point_x, point_y in points
        )

    @staticmethod
    def quaternion_to_yaw(x, y, z, w):
        """Convert a quaternion to a planar yaw angle."""
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def reinit_control(self):
        """Notify other nodes that a new waypoint sequence is active."""
        msg = Bool()
        msg.data = True
        self.reinit_pub.publish(msg)
        self.get_logger().info('Control reinitialized for new waypoint data.')


def main(args=None):
    rclpy.init(args=args)
    node = SingleGoalPursuit()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pursuit_vel.linear.x = 0.0
        node.pursuit_vel.angular.z = 0.0
        node.goal_pub.publish(node.pursuit_vel)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()