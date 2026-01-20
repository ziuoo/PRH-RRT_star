#!/usr/bin/env python3

import os
import rospy as rp
import pandas as pd

from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


class PathPublisher:
    """Global path publisher from CSV data."""

    def __init__(self):
        rp.init_node('Path_publisher_node', anonymous=False)
        self.init_variables()
        self.init_pubsub()
        self.main()

    def init_variables(self):
        csv_name = rp.get_param('~csv_file_name', 'csv_name.csv')
        csv_dir = os.path.join(
            os.path.dirname(os.path.realpath(__file__)), '..', 'csv')
        csv_path = os.path.join(csv_dir, csv_name)
        rp.loginfo(f"Loading CSV file: {csv_path}")
        self.csv_data = pd.read_csv(csv_path).to_numpy()

    def init_pubsub(self):
        self.pub_path = rp.Publisher(
            "/rover/global_path", Path, queue_size=1)
        self.pub_marker = rp.Publisher(
            "/rover/global_marker", MarkerArray, queue_size=1)

    def create_path_message(self, data) -> Path:
        msg_path = Path()
        msg_path.header.frame_id = 'map'
        msg_path.header.stamp = rp.Time.now()

        for i in range(len(data)):
            path_point = PoseStamped()
            path_point.pose.position.x = float(data[i, 0])
            path_point.pose.position.y = float(data[i, 1])
            path_point.pose.position.z = 0.1
            path_point.pose.orientation.x = 0
            path_point.pose.orientation.y = 0
            path_point.pose.orientation.z = 0
            path_point.pose.orientation.w = 1
            msg_path.poses.append(path_point)

        return msg_path

    def create_marker_message(self, data) -> MarkerArray:
        msg_markerarray = MarkerArray()

        for i in range(len(data)):
            marker = Marker()
            marker.id = i
            marker.header.frame_id = "map"
            marker.type = marker.SPHERE
            marker.action = marker.ADD
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            marker.color = ColorRGBA(0.0, 0.0, 1.0, 1.0)
            marker.pose.position.x = float(data[i, 0])
            marker.pose.position.y = float(data[i, 1])
            marker.pose.position.z = 0.1
            marker.pose.orientation.w = 1.0
            msg_markerarray.markers.append(marker)

        return msg_markerarray

    def main(self):
        path_msg = self.create_path_message(self.csv_data)
        marker_msg = self.create_marker_message(self.csv_data)

        rate = rp.Rate(1)
        while not rp.is_shutdown():
            self.pub_path.publish(path_msg)
            self.pub_marker.publish(marker_msg)
            rate.sleep()


if __name__ == '__main__':
    try:
        PathPublisher()
        rp.spin()
    except rp.ROSInterruptException:
        pass        
        


