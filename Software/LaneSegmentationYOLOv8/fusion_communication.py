#!/usr/bin/env python3

import rospy
import numpy as np
import math
import socket
import threading
import cv2

from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from ultralytics import YOLO


# ---------------- CONFIG ----------------

CAMERA_FOV = 90.0
ANGLE_RES = 0.5
CENTER_RAY = 270
TOTAL_RAYS = 541

LIDAR_RANGE_MAX = 20.0
MAP_SIZE = 600

JETSON_IP = "192.168.50.2"
PORT = 5000


# ---------------- GLOBAL VARIABLES ----------------

latest_ranges = None
lock = threading.Lock()

model = YOLO("hm.pt")


# ---------------- TCP CONNECTION ----------------

sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

print("Connecting to Jetson Nano...")

sock.connect((JETSON_IP, PORT))

print("Connected to Jetson Nano successfully")


# ---------------- CENTER 11-RAY DISTANCE ----------------
def get_middle_sector_distance(points):

    START_INDEX = 269
    END_INDEX = 273

    if len(points) < END_INDEX:
        print("Not enough LiDAR points:", len(points))
        return -1.0

    selected = points[START_INDEX:END_INDEX]

    valid_distances = []

    for i, (angle, distance) in enumerate(selected):

        if 0.05 < distance < LIDAR_RANGE_MAX:
            valid_distances.append(distance)

    if len(valid_distances) == 0:
        print("No valid rays in center sector")
        return -1.0

    avg = np.mean(valid_distances) 

    print("Center rays avg distance:", round(avg, 3))

    return avg


# ---------------- DRAW LIDAR MAP ----------------

def draw_lidar_map(ranges):

    img = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)

    center = MAP_SIZE // 2
    scale = MAP_SIZE / (2 * LIDAR_RANGE_MAX)

    for i, r in enumerate(ranges):

        angle = -135 + i * ANGLE_RES
        rad = math.radians(angle)

        r = min(r, LIDAR_RANGE_MAX)

        x = int(center + r * math.cos(rad) * scale)
        y = int(center - r * math.sin(rad) * scale)

        color = (100,100,100)

        if CENTER_RAY - 5 <= i <= CENTER_RAY + 5:
            color = (100,100,100)

        cv2.line(img, (center, center), (x, y), color, 1)

    cv2.circle(img, (center, center), 5, (255,255,255), -1)

    return img


# ---------------- LIDAR CALLBACK ----------------

def lidar_callback(msg):

    global latest_ranges

    points = []

    for point in pc2.read_points(msg, skip_nans=True):

        x, y, z = point[0], point[1], point[2]

        distance = math.sqrt(x**2 + y**2)
        angle = math.degrees(math.atan2(y, x))

        points.append((angle, distance))


    if len(points) == 0:
        print("No LiDAR points received")
        return


    # IMPORTANT: sort BEFORE slicing (same as working script)
    points.sort(key=lambda p: p[0])


    START_INDEX = 269
    END_INDEX = 273


    if len(points) < END_INDEX:

        print("Not enough rays:", len(points))
        return


    selected = points[START_INDEX:END_INDEX]


    valid_distances = []


    print("\n===== Rays 260–281 Debug =====")

    for i, (angle, distance) in enumerate(selected):

        #print(f"Index {START_INDEX+i} | Angle: {angle:.2f}° | Distance: {distance:.3f} m")

        if 0.05 < distance < LIDAR_RANGE_MAX:
            valid_distances.append(distance)


    if len(valid_distances) == 0:

        #print("Average distance: NO VALID VALUES")

        avg_distance = -1.0

    else:

        avg_distance = float(np.mean(valid_distances))

        print("Average distance:", round(avg_distance, 3), "m")


    message = f"{avg_distance:.3f}\n"


    try:

        sock.send(message.encode())

        print("Sent:", avg_distance)

    except:

        print("Connection lost with Jetson Nano")


    # still keep ranges for visualization
    ranges = [p[1] for p in points]

    with lock:

        latest_ranges = ranges


# ---------------- MAIN LOOP ----------------

def main():

    global latest_ranges

    rospy.init_node("fusion_communication_node")

    rospy.Subscriber("/cloud", PointCloud2, lidar_callback)

    cap = cv2.VideoCapture(0)

    if not cap.isOpened():

        print("Cannot open camera")

        return


    rospy.loginfo("Fusion communication node started")


    while not rospy.is_shutdown():

        ret, frame = cap.read()

        if not ret:
            continue


        with lock:

            if latest_ranges is None:

                cv2.imshow("Camera", frame)
                cv2.waitKey(1)
                continue

            ranges = latest_ranges.copy()


        results = model(frame)


        for box in results[0].boxes:

            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

            confidence = float(box.conf[0])
            class_id = int(box.cls[0])

            label_name = model.names[class_id]

            cv2.rectangle(frame,
                          (int(x1), int(y1)),
                          (int(x2), int(y2)),
                          (0,255,0), 2)

            text = f"{label_name} {confidence:.2f}"

            cv2.putText(frame,
                        text,
                        (int(x1), int(y1)-10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0,255,0),
                        2)


        lidar_img = draw_lidar_map(ranges)


        cv2.imshow("Camera", frame)
        cv2.imshow("LiDAR Map", lidar_img)

        cv2.waitKey(1)


    cap.release()

    cv2.destroyAllWindows()

    sock.close()


# ---------------- START ----------------

if __name__ == "__main__":

    main()
