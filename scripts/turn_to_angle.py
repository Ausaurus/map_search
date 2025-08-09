#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float32
import tf2_ros
from scipy.spatial.transform import Rotation as R
import numpy as np
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import actionlib
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion, Twist

class turn_to_guest:
    def __init__(self):
        rospy.init_node("turn_to_guest")
        self.angle_listener = rospy.Subscriber("/angle_to_selected", Float32, queue_size=10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.client.wait_for_server()

    def angle_callback(self, msg):
        try:
            trans = self.tf_buffer.lookup_transform("/base_link", "/map",
                                                    rospy.Time())
            x, y, z, w = trans.transform.rotation
            euler = self.quaternion_to_euler(x, y, z, w)
            new_quat = self.euler_to_quaternion(euler[0], euler[1], euler[2] +
                                                msg)
            translation = trans.transform.translation
            point = Point(translation.x, translation.y, translation.z)
            quat = Quaternion(new_quat[0], new_quat[1], new_quat[2],
                              new_quat[3])
            goal = Pose(position=point, orientation=quat)
            arrived = self.send_waypoints(self.client, goal)
            if arrived:

            # You can also access orientation: transform.transform.rotation.x, y, z, w
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn(f"Could not get transform: {e}")

    def quaternion_to_euler(self, x, y, z, w): # returns only z axis rotation
        # Define a quaternion (x, y, z, w)
        # Note: SciPy uses scalar-last convention (x, y, z, w)
        quaternion = np.array([x, y, z, w])

        # Create a Rotation object from the quaternion
        r = R.from_quat(quaternion)

        # Convert to Euler angles (e.g., 'zyx' order)
        # The order specifies the sequence of rotations (e.g., Z then Y then X)
        # degrees=True returns angles in degrees, otherwise in radians
        euler_angles = r.as_euler('xyz', degrees=False)
        return euler_angles

    def euler_to_quaternion(self, r, p, y):
        # Define Euler angles (e.g., yaw, pitch, roll in radians)
        # The order 'zyx' means rotation about Z, then Y, then X (common in robotics)
        # Create a Rotation object from Euler angles
        r = R.from_euler('xyz', [r, p, y])

        # Convert to quaternion (qx, qy, qz, qw)
        quaternion = r.as_quat()
        return quaternion

    def send_waypoints(self, client, waypoint):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()

        goal.target_pose.pose = waypoint

        rospy.loginfo(f"Sending waypoint {waypoint}")
        client.send_goal(goal)
        client.wait_for_result(rospy.Duration.from_sec(40.0))  # Wait for a max of 10 seconds
        rospy.loginfo(f"Waypoint {waypoint} reached or timeout reached")
        return True

