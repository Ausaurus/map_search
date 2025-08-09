#!/usr/bin/env python3
# Whenever detect guest
import rospy
from geometry_msgs.msg import Twist
from map_search.srv import *
from std_srvs.srv import *

class findout:
    def __init__(self):
        rospy.init_node('check_guest')
        rospy.wait_for_service('go_to_waypoint')
        rospy.wait_for_service('crop_value')
        self.go = rospy.ServiceProxy('go_to_waypoint', waypoint)
        self.crop = rospy.ServiceProxy('crop_value', SetBool)


    def next_waypoint(self, room_no):
        reached = self.go(room_no)
        if reached:
            rospy.logerr("waypoint reached")
        else:
            rospy.logerr() # Error message

    def run(self):
        while True:
            number_of_loops = 0
            while not _360:
                if number_of_loops == 0:
                    break
                frame_check()
                centre_person()
                take_photo()
                if guest_done:
                    self.crop(success=True)
                else:
                    pass
            number_of_loops = number_of_loops + 1
            self.next_waypoint(number_of_loops)




if __name__ == "__main__":
    guests = findout()
    guests.run()
