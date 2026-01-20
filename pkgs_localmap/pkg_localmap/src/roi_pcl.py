#!/usr/bin/env python3
# -- coding: utf-8 --

import rospy
from sensor_msgs.msg import PointCloud2
import numpy as np
from std_srvs.srv import *

def filter_cloud(input_cloud):
    # Convert ROS pointcloud message to numpy array
    pointcloud = np.frombuffer(input_cloud.data, dtype=np.uint8).reshape(-1, input_cloud.point_step)

    # Crop the pointcloud to the desired range
    x_min = rospy.get_param('~x_min', -10)
    x_max = rospy.get_param('~x_max', 10)
    y_min = rospy.get_param('~y_min', -10)
    y_max = rospy.get_param('~y_max', 10)
    z_min = rospy.get_param('~z_min', -2)
    z_max = rospy.get_param('~z_max', 2)
    # minimum radius around robot to exclude (meters)
    min_radius = rospy.get_param('~min_radius', 1.0)

    # Extract x, y, z fields using offsets
    x_offset = next(f.offset for f in input_cloud.fields if f.name == 'x')
    y_offset = next(f.offset for f in input_cloud.fields if f.name == 'y')
    z_offset = next(f.offset for f in input_cloud.fields if f.name == 'z')

    # Extract x, y, z coordinates
    x = pointcloud[:, x_offset:x_offset+4].copy().view(np.float32).flatten()
    y = pointcloud[:, y_offset:y_offset+4].copy().view(np.float32).flatten()
    z = pointcloud[:, z_offset:z_offset+4].copy().view(np.float32).flatten()

    # Create mask based on the ROI
    mask = (x >= x_min) & (x <= x_max) & (y >= y_min) & (y <= y_max) & (z >= z_min) & (z <= z_max)

    # Exclude points within a minimum radius around the robot (in XY plane)
    # try:
    #     r2 = x**2 + y**2
    #     mask = mask & (r2 >= (min_radius ** 2))
    # except Exception:
    #     pass

    # Apply mask to pointcloud
    cropped_pointcloud = pointcloud[mask]

    # Update the PointCloud2 message
    output_cloud = PointCloud2()
    output_cloud.header = input_cloud.header
    output_cloud.height = 1
    output_cloud.width = cropped_pointcloud.shape[0]
    output_cloud.fields = input_cloud.fields
    output_cloud.is_bigendian = input_cloud.is_bigendian
    output_cloud.point_step = input_cloud.point_step
    output_cloud.row_step = cropped_pointcloud.shape[0] * input_cloud.point_step
    output_cloud.is_dense = True

    # Convert to bytes and assign to PointCloud2 message
    output_cloud.data = cropped_pointcloud.tobytes()

    # Publish the filtered pointcloud
    pub.publish(output_cloud)

if __name__ == '__main__':
    rospy.init_node('roi_filter')
    
    input_topic = rospy.get_param('~input_topic')
    output_topic = rospy.get_param('~output_topic')
    
    pub = rospy.Publisher(output_topic, PointCloud2, queue_size=1)
   
    filter_cloud(rospy.wait_for_message(input_topic, PointCloud2))
    sub = rospy.Subscriber(input_topic, PointCloud2, filter_cloud)
    
    rospy.spin()

