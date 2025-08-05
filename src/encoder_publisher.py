#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Int64MultiArray, MultiArrayDimension
from math import pi


class EncoderPublisher():
    def __init__(self, joint_state_topic, encoder_ticks_per_rotation, encoder_topic):
        rospy.init_node("encoder_publisher")

        rospy.Subscriber(joint_state_topic, JointState,
                         self.encoder_position_callback, queue_size=1)

        self.pub = rospy.Publisher(
            encoder_topic, Int64MultiArray, queue_size=10)

        self.ticks_per_rotation = encoder_ticks_per_rotation
        self.left_position = 0
        self.right_position = 0

        left = MultiArrayDimension()
        left.label = "left_ticks"
        right = MultiArrayDimension()
        right.label = "right_ticks"

        self.encoder_msg = Int64MultiArray()
        self.encoder_msg.layout.dim = [left, right]

        self.left_ticks = 0
        self.right_ticks = 0

        while not rospy.is_shutdown():
            rospy.spin()

    def encoder_position_callback(self, msg):
        curr_right_position, curr_left_position = msg.position

        if(curr_left_position == 0 or curr_right_position == 0):
            return

        left_ticks = self.rotation_to_ticks(
            curr_left_position)
        right_ticks = self.rotation_to_ticks(
            curr_right_position)

        self.encoder_msg.data = [left_ticks -
                                 self.left_ticks, right_ticks-self.right_ticks]
        self.pub.publish(self.encoder_msg)

        self.left_ticks = left_ticks
        self.right_ticks = right_ticks

    def rotation_to_ticks(self, angle):
        ticks = (angle*self.ticks_per_rotation)/(2*pi)
        return int(ticks)


if __name__ == "__main__":
    joint_state_topic = "joint_states"
    encoder_topic = "encoder_ticks"
    encoder_ticks_per_rotation = rospy.get_param("encoder/ticks_per_rotation")
    encoder = EncoderPublisher(
        joint_state_topic, encoder_ticks_per_rotation, encoder_topic)
