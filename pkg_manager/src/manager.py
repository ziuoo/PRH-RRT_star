#!/usr/bin/env python3
"""Rover navigation manager for path tracking."""

import os
import csv
import time
import rospy as rp
import numpy as np

from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path, Odometry
from visualization_msgs.msg import Marker
from std_srvs.srv import SetBool, SetBoolResponse
from tf.transformations import euler_from_quaternion


class AutoManager:
    """Rover navigation manager."""

    HEADING_HISTORY_SIZE = 100
    MARKER_SCALE = 0.3
    MARKER_Z_POSITION = 0.1
    CONTROL_RATE = 10
    FINAL_WAYPOINT_THRESHOLD = 0.4

#%% ROS Initialization
    def __init__(self):
        self.init_variables()
        self.init_pubsub()
        rp.on_shutdown(self._write_logs)
        self.main()

    def init_variables(self):
        """Initialize instance variables and load ROS parameters."""
        self.odom = Odometry()
        self.local_path = Path()
        self.global_path = Path()

        self.has_local_path = False
        self.is_stopped = False
        self.has_global_path = False

        self.waypoint_index = 0
        self.filtered_heading_angle = 0.0
        self.current_heading_angle = 0.0
        self.heading_angle_history = []
        self.heading_angle_variance = 0.0

        self.total_distance = 0.0
        self._last_position = None
        self.samples = []
        self._sample_counter = 0
        self._logs_written = False
        self._first_sample_taken = False

        self.sample_down_factor = self._get_param_int(
            '~sample_down_factor', 10)
        self.const_velocity = self._get_param_float(
            '~const_vel', 1.5)
        self.filter_alpha = self._get_param_float(
            '~filter_alpha', 0.3)
        self.local_path_index = self._get_param_int(
            '~local_path_index', 5)
        self.waypoint_threshold = self._get_param_float(
            '~waypoint_threshold', 3.0)

    @staticmethod
    def _get_param_int(param_name: str, default: int) -> int:
        """Get integer parameter from ROS server."""
        try:
            return int(rp.get_param(param_name, default))
        except Exception:
            return default

    @staticmethod
    def _get_param_float(param_name: str, default: float) -> float:
        """Get float parameter from ROS server."""
        try:
            return float(rp.get_param(param_name, default))
        except Exception:
            return default

    def init_pubsub(self):
        """Initialize ROS subscribers, publishers, and services."""
        rp.wait_for_message('/rover/global_path', Path)
        rp.wait_for_message('/rover/odom', Odometry)

        rp.Subscriber('/rover/global_path', Path, self.callback_global_path)
        rp.Subscriber('/rover/odom', Odometry, self.callback_odometry)
        rp.Subscriber('/rover/local_path', Path, self.callback_local_path)

        rp.Service('/rover/stop_flag', SetBool, self.handle_stop_flag)

        self.pub_cmd_ = rp.Publisher('/rover/cmd', Twist, queue_size=1)
        self.pub_waypoint_idx_ = rp.Publisher(
            '/rover/waypoint_idx', Marker, queue_size=1)

    def _write_logs(self):
        """Write navigation data to CSV log file."""
        if self._logs_written:
            return

        try:
            timestamp = time.strftime("%Y%m%d_%H%M%S", time.localtime())
            base_dir = os.path.dirname(os.path.realpath(__file__))
            logs_dir = os.path.join(base_dir, '..', 'logs')
            os.makedirs(logs_dir, exist_ok=True)

            output_path = os.path.join(logs_dir, f'manager_log_prh_{timestamp}.csv')
            with open(output_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    'total_distance_m', 'x_m', 'y_m',
                    'heading_ang_rad', 'heading_ang_variance_rad2'
                ])
                for timestamp, x, y, distance, heading, variance in self.samples:
                    writer.writerow([
                        f"{distance:.6f}", f"{x:.6f}", f"{y:.6f}",
                        f"{heading:.6f}", f"{variance:.6f}"
                    ])
                rp.loginfo(f"Wrote {len(self.samples)} samples to {output_path}")
        except Exception as e:
            rp.logwarn(f"Failed to write manager logs: {e}")
        finally:
            self._logs_written = True

#%% Message Callbacks
    def callback_odometry(self, data: Odometry):
        """Store odometry message."""
        self.odom = data

    def callback_global_path(self, data: Path):
        """Store global path message."""
        self.global_path = data
        self.has_global_path = True

    def callback_local_path(self, data: Path):
        """Store local path message."""
        self.local_path = data
        self.has_local_path = True

    def handle_stop_flag(self, request):
        """Update stop flag status."""
        self.is_stopped = request.data
        response = SetBoolResponse()
        response.success = True
        response.message = "Stop flag updated"
        return response

#%% Update&Calculation Functions
    def update_waypoint_index(
            self, global_path: Path,
            dist_threshold: float,
            current_index: int) -> tuple:
        """Update global path waypoint index based on perpendicular distance."""
        path_poses = global_path.poses
        path_length = len(path_poses)
        next_index = current_index

        perp_dist = self.calculate_perpendicular_distance(
            self.odom.pose.pose.position, path_poses, next_index)

        if perp_dist < dist_threshold:
            if next_index >= path_length - 1:
                is_complete = perp_dist < self.FINAL_WAYPOINT_THRESHOLD
            else:
                next_index += 1
                is_complete = False
        else:
            is_complete = False

        return next_index, is_complete

    def calculate_target_heading(
            self, target_x: float, target_y: float) -> float:
        """Calculate target heading angle using pure pursuit."""
        vehicle_x = self.odom.pose.pose.position.x
        vehicle_y = self.odom.pose.pose.position.y

        target_heading = np.arctan2(
            target_y - vehicle_y, target_x - vehicle_x)
        return self.normalize_angle(target_heading)

    def calculate_filtered_heading(
            self, target_heading: float,
            filtered_heading: float, alpha: float) -> float:
        """Apply low-pass filter to heading angle."""
        angle_diff = target_heading - filtered_heading
        angle_diff = self.normalize_angle(angle_diff)

        filtered = filtered_heading + alpha * angle_diff
        return self.normalize_angle(filtered)

    def update_heading_statistics(self, heading_angle: float):
        """Update heading history and variance statistics."""
        self.current_heading_angle = heading_angle
        self.heading_angle_history.append(heading_angle)

        if len(self.heading_angle_history) > self.HEADING_HISTORY_SIZE:
            self.heading_angle_history.pop(0)

        if len(self.heading_angle_history) > 1:
            unwrapped = np.unwrap(self.heading_angle_history)
            self.heading_angle_variance = np.var(unwrapped)

#%% Utility Functions
    def get_yaw_from_odometry(self) -> float:
        """Extract yaw angle from odometry quaternion and normalize."""
        orientation = self.odom.pose.pose.orientation
        quaternion = [
            orientation.x, orientation.y,
            orientation.z, orientation.w
        ]

        euler_angles = euler_from_quaternion(quaternion)
        yaw = euler_angles[2]
        return self.normalize_angle(yaw)

    def normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-π, π] range."""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

    def calculate_perpendicular_distance(
            self, position, path_poses: list,
            path_index: int) -> float:
        """Calculate perpendicular distance from vehicle to path segment."""
        vehicle_x, vehicle_y = position.x, position.y

        current_pose = path_poses[path_index].pose.position
        prev_index = -1 if path_index == 0 else path_index - 1
        prev_pose = path_poses[prev_index].pose.position

        x_curr, y_curr = current_pose.x, current_pose.y
        x_prev, y_prev = prev_pose.x, prev_pose.y
        a = x_curr - x_prev
        b = y_curr - y_prev
        c = -x_curr * a - y_curr * b

        perp_dist = abs(a * vehicle_x + b * vehicle_y + c) / np.sqrt(
            a**2 + b**2)
        return perp_dist

#%% Visualization Functions
    def create_waypoint_marker(self, waypoint_index: int) -> Marker:
        """Create visualization marker for current waypoint."""
        waypoint = self.global_path.poses[waypoint_index].pose.position

        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = rp.Time.now()
        marker.id = waypoint_index
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.scale.x = self.MARKER_SCALE
        marker.scale.y = self.MARKER_SCALE
        marker.scale.z = self.MARKER_SCALE

        marker.color = ColorRGBA(1.0, 0.0, 1.0, 1.0)

        marker.pose.position.x = waypoint.x
        marker.pose.position.y = waypoint.y
        marker.pose.position.z = self.MARKER_Z_POSITION
        marker.pose.orientation.w = 1.0

        return marker

#%% Main Control Loop
    def main(self):
        """Main navigation control loop."""
        rate = rp.Rate(self.CONTROL_RATE)
        cmd = Twist()

        filtered_heading = self.get_yaw_from_odometry()
        path_complete = False

        while not rp.is_shutdown():
            try:
                current_x = float(self.odom.pose.pose.position.x)
                current_y = float(self.odom.pose.pose.position.y)

                if self._last_position is not None:
                    dx = current_x - self._last_position[0]
                    dy = current_y - self._last_position[1]
                    distance = np.sqrt(dx**2 + dy**2)
                    self.total_distance += distance

                self._last_position = (current_x, current_y)

                if self._sample_counter % max(1, self.sample_down_factor) == 0:
                    if self._first_sample_taken or self._last_position is not None:
                        self.samples.append((
                            time.time(), current_x, current_y,
                            self.total_distance,
                            self.current_heading_angle,
                            self.heading_angle_variance
                        ))
                        self._first_sample_taken = True
                self._sample_counter += 1

            except Exception as e:
                rp.logwarn(f"Error updating distance: {e}")

            if self.has_global_path:
                self.waypoint_index, path_complete = self.update_waypoint_index(
                    self.global_path, self.waypoint_threshold,
                    self.waypoint_index)

                if self.has_local_path and not self.is_stopped:
                    path_poses = self.local_path.poses

                    if len(path_poses) <= self.local_path_index:
                        chosen_index = len(path_poses) - 1
                        target_velocity = chosen_index * 0.1
                    else:
                        chosen_index = self.local_path_index
                        target_velocity = self.const_velocity

                    target_point = path_poses[chosen_index].pose.position
                    target_heading = self.calculate_target_heading(
                        target_point.x, target_point.y)

                    self.update_heading_statistics(target_heading)

                    filtered_heading = self.calculate_filtered_heading(
                        target_heading, filtered_heading, self.filter_alpha)

                    if path_complete:
                        target_velocity = 0.0
                        filtered_heading = self.get_yaw_from_odometry()
                        rp.loginfo("Path complete: reached final waypoint")

                    cmd.linear.x = target_velocity
                    cmd.angular.z = filtered_heading
                else:
                    cmd.linear.x = 0.0
                    cmd.angular.z = self.get_yaw_from_odometry()

                marker_msg = self.create_waypoint_marker(self.waypoint_index)
                self.pub_waypoint_idx_.publish(marker_msg)
                self.pub_cmd_.publish(cmd)

            rate.sleep()

        try:
            self._write_logs()
        except Exception as e:
            rp.logwarn(f"Failed to write logs on exit: {e}")


if __name__ == '__main__':
    rp.init_node('Automanager_node', anonymous=False)
    AutoManager()
    rp.spin()