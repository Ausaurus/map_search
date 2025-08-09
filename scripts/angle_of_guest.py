#!/usr/bin/env python3
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
import cv2
from ultralytics import YOLO
import math
from std_msgs.msg import Float32
from std_srvs.srv import *

class angle:
    def __init__(self):
        rospy.init_node('turn_to_guest')
        self.image_sub = rospy.Subscriber("/filter_image", Image, self.angle_of_guest)
        self.bridge = CvBridge()
        self.model = YOLO('/home/i_h8_ros/catkin_ws/src/ffm_pkg/yolov8n.pt')
        self.angle_pub = rospy.Publisher('/angle_to_selected', Float32,
                                         queue_size=10)

    def angle_of_guest(self, img):
        width = img.shape[1]
        middle_x = width / 2

        results = self.model(img, stream=False)
        people_info = []

        for boxes in results[0].boxes:
            cls_id = int(boxes.cls[0])
            confidence = boxes.conf[0]

            if cls_id == 0 and confidence > 0.70:
                box = boxes.xyxy[0].tolist()
                x1, y1, x2, y2 = map(int, box)
                center_x = (x1 + x2) // 2
                center_y = (y1 + y2) // 2

                people_info.append((center_x, center_y, box))

        if people_info:
            people_info.sort(key=lambda x: x[0])  # Closest first
            closest_x, closest_y, box= people_info[0]

            # Draw all boxes, highlight the rightmost
            for i, (cx, cy, b) in enumerate(people_info):
                x1, y1, x2, y2 = map(int, b)
                color = (0, 0, 255) if i == 0 else (0, 255, 0)
                label = "Closest" if i == 0 else "Person"
                cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
                cv2.putText(img, label, (x1, y1 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

            offset = closest_x - middle_x
            angle = math.atan2(closest_y, offset)
            angle = angle if offset < 0 else -angle

            if angle > 0:
                self.angle_pub.publish(angle)

            print(f"\nClosest Person Angle = {angle:.4f} rad\n")

        cv2.imshow('Person Detection', img)
        cv2.waitKey(1)

if __name__ == "__main__":
    ang = angle()
    rospy.spin()

