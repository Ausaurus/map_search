#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from ultralytics import YOLO
import cv2
from cv_bridge import CvBridge
from std_srvs.srv import *

class take_photo:
    def __init__(self):
        rospy.init_node('take_photo')
        rospy.Subscriber('/filter_image', Image, self.get_photo_callback)
        self.model = YOLO('/home/i_h8_ros/catkin_ws/src/ffm_pkg/yolov8n.pt')
        self.bridge = CvBridge()
        self.start_take_photo = False
        service = rospy.Service("take_photo", SetBool,
                                self.start_take_photo_op)

    def start_take_photo_op(self, req):
        self.start_take_photo = True
        return SetBoolResponse(True)

    def get_photo_callback(self, msg):
        if not self.start_take_photo:
            return None
        results = self.model(msg, stream=False)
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
            image_cv2 = None
            cropped_image = None
            x1, y1, x2, y2 = map(int, box)
            image_cv2 = self.bridge.imgmsg_to_cv2(msg, "rgba")
            cropped_image = image_cv2[x1:x2, y1:y2]
            cv2.imwrite("/home/i_h8_ros/ffm_ws/src/map_search/face.png",
                        cropped_image)
            self.start_take_photo = False
