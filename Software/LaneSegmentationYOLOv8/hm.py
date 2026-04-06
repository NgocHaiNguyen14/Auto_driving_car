#!/usr/bin/env python3

import rospy
import numpy as np
import math
import cv2
import threading

from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2

from ultralytics import YOLO

# ---------------- CONFIG ----------------

IMAGE_WIDTH = 1280
CAMERA_FOV = 90.0      # CHANGE to your real camera FOV
ANGLE_RES = 0.5        # 270° / 540
CENTER_RAY = 270       # camera aligned with ray 271 (0-indexed)

# ----------------------------------------

latest_ranges = None
lock = threading.Lock()

model = YOLO("hm.pt")

# ----------------------------------------

def lidar_callback(msg):
    global latest_ranges

    points = []

    for point in pc2.read_points(msg, skip_nans=True):
        x, y, z = point[0], point[1], point[2]

        distance = math.sqrt(x**2 + y**2)
        angle = math.degrees(math.atan2(y, x))

        points.append((angle, distance))

    points.sort(key=lambda p: p[0])
    ranges = [p[1] for p in points]

    with lock:
        latest_ranges = ranges


# ----------------------------------------

def main():
    global latest_ranges

    rospy.init_node("fusion_node")
    rospy.Subscriber("/cloud", PointCloud2, lidar_callback)

    cap = cv2.VideoCapture(0)

    if not cap.isOpened():
        print("Cannot open camera")
        return

    rospy.loginfo("Fusion node started")

    while not rospy.is_shutdown():

        ret, frame = cap.read()
        if not ret:
            continue

        with lock:
            if latest_ranges is None:
                cv2.imshow("Fusion", frame)
                cv2.waitKey(1)
                continue
            ranges = latest_ranges.copy()

        results = model(frame)

        for box in results[0].boxes:

            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            x_center = (x1 + x2) / 2.0

            # pixel → angle
            theta = ((x_center - IMAGE_WIDTH/2) /
                     (IMAGE_WIDTH/2)) * (CAMERA_FOV/2)

            # angle → ray index
            ray_index = int(CENTER_RAY + theta / ANGLE_RES)
            ray_index = max(0, min(540, ray_index))

            if ray_index < len(ranges):
                distance = ranges[ray_index]
                label = f"{distance:.2f} m"

                cv2.putText(frame,
                            label,
                            (int(x1), int(y1)-10),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (0,255,0),
                            2)

        cv2.imshow("Fusion", frame)
        cv2.waitKey(1)

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
