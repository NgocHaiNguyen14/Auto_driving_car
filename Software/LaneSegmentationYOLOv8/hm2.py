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

CAMERA_FOV = 90.0
ANGLE_RES = 0.5
CENTER_RAY = 270
TOTAL_RAYS = 541

LIDAR_RANGE_MAX = 10.0
MAP_SIZE = 600

# ----------------------------------------

latest_ranges = None
lock = threading.Lock()

model = YOLO("hm.pt")

# ----------------------------------------
# LiDAR callback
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
# Draw LiDAR 2D map
# ----------------------------------------

def draw_lidar_map(ranges, highlighted_ray=None):

    img = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
    center = MAP_SIZE // 2
    scale = MAP_SIZE / (2 * LIDAR_RANGE_MAX)

    for i, r in enumerate(ranges):

        angle = -135 + i * ANGLE_RES
        rad = math.radians(angle)

        r = min(r, LIDAR_RANGE_MAX)

        x = int(center + r * math.cos(rad) * scale)
        y = int(center - r * math.sin(rad) * scale)

        color = (100, 100, 100)

        if highlighted_ray is not None and i == highlighted_ray:
            color = (0, 0, 255)

        cv2.line(img, (center, center), (x, y), color, 1)

    cv2.circle(img, (center, center), 5, (255,255,255), -1)

    return img


# ----------------------------------------
# Main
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

        IMAGE_WIDTH = frame.shape[1]

        with lock:
            if latest_ranges is None:
                cv2.imshow("Camera", frame)
                cv2.waitKey(1)
                continue
            ranges = latest_ranges.copy()

        results = model(frame)

        highlighted_ray = None

        for box in results[0].boxes:

            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            confidence = float(box.conf[0])
            class_id = int(box.cls[0])
            label_name = model.names[class_id]

            x_center = (x1 + x2) / 2.0

            # Angle mapping (corrected sign)
            theta = -((x_center - IMAGE_WIDTH/2) /
                      (IMAGE_WIDTH/2)) * (CAMERA_FOV/2)

            ray_index = int(CENTER_RAY + theta / ANGLE_RES)
            ray_index = max(0, min(TOTAL_RAYS-1, ray_index))

            if ray_index < len(ranges):
                highlighted_ray = ray_index

            # Draw bounding box
            cv2.rectangle(frame,
                          (int(x1), int(y1)),
                          (int(x2), int(y2)),
                          (0,255,0), 2)

            # Show label + probability only
            text = f"{label_name} {confidence:.2f}"

            cv2.putText(frame,
                        text,
                        (int(x1), int(y1)-10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0,255,0),
                        2)

        lidar_img = draw_lidar_map(ranges, highlighted_ray)

        cv2.imshow("Camera", frame)
        cv2.imshow("LiDAR Map", lidar_img)

        cv2.waitKey(1)

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
