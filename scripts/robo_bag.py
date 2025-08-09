#!/usr/bin/env python3

import rospy
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist

class TurtleBotApproach:
    def __init__(self):
        rospy.init_node('turtlebot_proportional_control_node')
        self.vel_pub = rospy.Publisher('/mobile_base/commands/velocity', Twist, queue_size=10)
        self.reach_distance_pub = rospy.Publisher('/reach_distance', Bool, queue_size=10)
        rospy.Subscriber('/bag_distance', Float32, self.distance_callback)
        rospy.Subscriber('/bag_angle', Float32, self.angle_callback)

        self.target_distance = 0.3  # meters
        self.target_angle = 1.5       # radian

        self.max_linear_vel = 0.1    # constant linear velocity
        self.max_angular_vel = 0.3   # constant angular velocity

        self.cmd_vel = Twist()
        self.distance_to_bag = None
        self.angle_to_bag = None
        self.has_reached_distance = False

    def distance_callback(self, msg):
        self.distance_to_bag = msg.data / 1000  # mm to meters
        self.update_velocity()

    def angle_callback(self, msg):
        self.angle_to_bag = msg.data
        self.update_velocity()

    def update_velocity(self):
        if self.distance_to_bag is None or self.angle_to_bag is None:
            rospy.loginfo("Waiting for distance and angle measurements...")
            return

        error_dist = self.distance_to_bag - self.target_distance
        error_ang = self.angle_to_bag - self.target_angle

        # Stop if bag is within distance threshold
        if abs(error_dist) <= 0.1:
            if not self.has_reached_distance:
                rospy.loginfo("Target distance reached. Stopping robot.")
                self.cmd_vel.linear.x = 0
                self.cmd_vel.angular.z = 0
                self.vel_pub.publish(self.cmd_vel)
                self.reach_distance_pub.publish(True)
                self.has_reached_distance = True
            return

        # Move at max velocity
        self.cmd_vel.linear.x = self.max_linear_vel
        print(f"\nerror={error_ang}\n")

        if error_ang > 0.5 and self.angle_to_bag != 0:
            self.cmd_vel.angular.z = self.max_angular_vel

        elif error_ang < -0.5 and self.angle_to_bag != 0:
            self.cmd_vel.angular.z = -self.max_angular_vel

        else:
            self.cmd_vel.angular.z = 0

        rospy.loginfo(f'Constant velocity - Linear: {self.cmd_vel.linear.x:.2f}, Angular: {self.cmd_vel.angular.z:.2f}')
        self.vel_pub.publish(self.cmd_vel)


    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        turtlebot_approach = TurtleBotApproach()
        turtlebot_approach.run()
    except rospy.ROSInterruptException:
        pass
