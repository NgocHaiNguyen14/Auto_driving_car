#!/usr/bin/env python3

import rospy
import math
import numpy as np
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2


START_INDEX = 260
END_INDEX = 281

LIDAR_RANGE_MAX = 10.0


def lidar_callback(msg):

    points = []

    for point in pc2.read_points(msg, skip_nans=True):

        x, y, z = point[0], point[1], point[2]

        distance = math.sqrt(x**2 + y**2)
        angle = math.degrees(math.atan2(y, x))

        points.append((angle, distance))


    if len(points) == 0:
        print("No LiDAR points received")
        return


    # Sort points by angle
    points.sort(key=lambda p: p[0])


    if len(points) < END_INDEX:

        print("Not enough rays:", len(points))
        return


    selected = points[START_INDEX:END_INDEX]


    valid_distances = []


    print("\n===== Rays 260–281 Debug =====")

    for i, (angle, distance) in enumerate(selected):

        print(f"Index {START_INDEX+i} | Angle: {angle:.2f}° | Distance: {distance:.3f} m")

        if 0.05 < distance < LIDAR_RANGE_MAX:
            valid_distances.append(distance)


    if len(valid_distances) == 0:

        print("Average distance: NO VALID VALUES")

    else:

        avg = np.mean(valid_distances)

        print("Average distance:", round(avg, 3), "m")


def main():

    rospy.init_node("lidar_ray_debug")

    rospy.Subscriber("/cloud",
                     PointCloud2,
                     lidar_callback)

    rospy.loginfo("Monitoring rays 260–281...")

    rospy.spin()


if __name__ == "__main__":

    main()
