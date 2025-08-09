#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
from ultralytics import YOLO
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist
import threading
import queue
from collections import deque
from std_msgs.msg import Int32, Bool
import math 
import pyzed.sl as sl


class BagDetector:
    def __init__(self):
        rospy.init_node('bag_detection_node')

        # Publishers
        self.distance_pub = rospy.Publisher('/bag_distance', Float32, queue_size=10)
        self.angle_pub = rospy.Publisher('/bag_angle', Float32, queue_size=10)
        self.velocity_pub = rospy.Publisher('/mobile_base/commands/velocity', Twist, queue_size=10)
       
        #Subscribe for the side of bag
        rospy.Subscriber('/pointing_hand', Int32, self.pointing_hand_callback)
        self.bag_side = 0

        # Subscriber for target distance
        rospy.Subscriber('/reach_distance', Bool, self.reach_distance_callback)

        # Initialize ZED camera
        self.zed = sl.Camera()
        init_params = sl.InitParameters()
        # init_params.camera_resolution = sl.RESOLUTION.HD720  # or sl.RESOLUTION.HD1080 or sl.RESOLUTION.VGA
        # init_params.camera_fps = 30 # Set camera framerate
        init_params.coordinate_units = sl.UNIT.MILLIMETER
        self.runtime_parameters = sl.RuntimeParameters()
        # Open the ZED camera
        err = self.zed.open(init_params)
        if err != sl.ERROR_CODE.SUCCESS:
            rospy.logerr(f"Error {err} opening ZED camera. Exiting.")
            exit(1)

        # Create a sl.Mat object to store the image
        self.image_zed = sl.Mat()
        self.depth_zed = sl.Mat()
        self.point_cloud = sl.Mat()

        # Frame queue
        self.frame_queue = queue.Queue(maxsize=10)
        
        # Load YOLO model
        self.model = YOLO("/home/lucas/catkin_ws/src/cml/take_bag/src/bag_detection/yolo12n.pt")
        self.model.cuda()
        self.top_boxes = deque(maxlen=2)  # Keeping the top 2 confident bag result
        
        # Start processing thread
        self.processing_thread = threading.Thread(target=self.capture)
        self.processing_thread.daemon = True #run process_frames at the background, and set to daemon so that when main program stop, the background stop also
        self.processing_thread.start()

    def pointing_hand_callback(self, msg):
        if msg:
            self.bag_side = msg.data

    def reach_distance_callback(self, msg):
        if msg.data:
            rospy.loginfo("Target distance reached. Shutting down node.")
            rospy.signal_shutdown("Shutting down due to reaching the target distance.")

    def process_frames(self):
        while not rospy.is_shutdown():
            try:
                if (not self.frame_queue.empty()):
                    depth, image = self.frame_queue.get()
                    width= self.color_image.shape[1]
                    middle_x = width /2 
                    depth_value = None
                    angle = None
                    # Run YOLO inference
                    results = self.model(image, stream=False)
                    detections = []
                    top_center = []
                    for boxes in results[0].boxes:  
                        confidence = boxes.conf[0]
                        class_id = int(boxes.cls[0]) # Get the class ID

                        if confidence > 0.75 and class_id == 0:
                            box = boxes.xyxy[0].tolist()  # [x1, y1, x2, y2]
                            detections.append((confidence, box))

                    # Sort and store top 2 confidence boxes
                    detections.sort(reverse=True, key=lambda x: x[0])  # Sort by confidence
                    self.top_boxes.clear()
                    self.top_boxes.extend(detections[:2])  # Keep only top 2
                    
                    if self.top_boxes:
                        for _, box in self.top_boxes:
                            x1, y1, x2, y2 = map(int, box)
                            print(f"\nx1={x1},\tx2={x2},\ty1={y1}\ty2={y2}")
                            # Annotate and display
                            cv2.rectangle(self.color_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                            cv2.putText(self.color_image, 'Bag detected', (x1, y1 - 10), 
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                            center_x = (x1 + x2) // 2
                            center_y = (y1 + y2) // 2
                            top_center.append((center_x, center_y))
                    x_of_bag = 0
                    y_of_bag = 0

                    #for the case of two bag appearing
                    if len(top_center) == 2:
                        for i  in top_center:
                            #obtain distance and coordinates of left bag if left bag is choosen 
                            if (i[0] - middle_x >0) and  (1==1):
                                err,depth_value = depth.get_value(i[0], i[1])
                                x_of_bag = i[0]
                                y_of_bag = i[1]
                                depth_value = float(depth_value)

                            #obtain distance of right bag if right bag is choosen
                            if (i[0] - middle_x <0) and  (self.bag_side==2):
                                err,depth_value = depth.get_value(i[0], i[1])
                                x_of_bag = i[0]
                                y_of_bag = i[1]
                                depth_value = float(depth_value)

                    #IF only one bag, obtain its distance directly
                    if len(top_center) ==1 :
                            err,depth_value = depth.get_value(top_center[0][0], top_center[0][1])
                            x_of_bag = top_center[0][0]
                            y_of_bag = top_center[0][1]
                            # if self.depth_zed.dtype == np.uint16:
                            depth_value = float(depth_value)
                    
                    #Calculate angle offset
                    if x_of_bag != 0 and depth_value is not None:
                        offset = x_of_bag - middle_x
                        angle = math.atan2(y_of_bag,offset)

                        #make angle positive if at 2nd quadrant(anticlock), positive if at 1st (clockwise)
                        if offset<0:
                            angle = angle

                        else:
                            angle = -angle

                    # Publish results
                    self.distance_pub.publish(depth_value)
                    self.angle_pub.publish(angle)
                    print(f"\n\ndistance={depth_value}\n\nangle={angle}")
                    
                        
                    # else:
                    #     # No bag detected - move forward
                    #     move_cmd = Twist()
                    #     move_cmd.linear.x = 0.0  # Move forward at 0.1 m/s
                    #     move_cmd.angular.z = 0.0
                    #     self.velocity_pub.publish(move_cmd)
                    
                    # Display results
                    cv2.imshow('Bag Detection', self.color_image)
                    cv2.waitKey(1)
            except Exception as e:
                rospy.logerr(f"Error in processing thread: {str(e)}")
    
    def capture(self):
        while not rospy.is_shutdown():
            if self.zed.grab(self.runtime_parameters) == sl.ERROR_CODE.SUCCESS:
                # Retrieve RGB image
                self.zed.retrieve_image(self.image_zed, sl.VIEW.LEFT)
                self.color_image = self.image_zed.get_data()

                #convert into RGB format for opencv
                self.color_image = cv2.cvtColor(self.color_image, cv2.COLOR_BGRA2BGR)

                # Retrieve Depth image
                self.zed.retrieve_measure(self.depth_zed, sl.MEASURE.DEPTH)

                if not self.frame_queue.full():
                    self.frame_queue.put((self.depth_zed,self.color_image))
            rospy.Rate(30).sleep()

if __name__ == '__main__':
    try:
        detector = BagDetector()
        detector.process_frames()
    except rospy.ROSInterruptException:
        pass