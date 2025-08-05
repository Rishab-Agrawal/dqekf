#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
import math
from matplotlib import pyplot as plt
import numpy as np

true_pose = [0,0,0]
calculated_pose = [0,0,0]
filtered_pose = [0,0,0]
cpe_c = 0
fpe_c = 0
cy_c = 0
fy_c = 0
cpe_c_list = []
fpe_c_list = []
cy_c_list = []
fy_c_list = []

def main():
    global cpe_c
    global fpe_c
    global cy_c
    global fy_c
    global cpe_c_list
    global fpe_c_list
    global cy_c_list
    global fy_c_list

    rospy.init_node('graph')

    rospy.Subscriber('/gazebo_odom', Odometry, true_callback)
    rospy.Subscriber('/calculated_odom', Odometry, calculated_callback)
    rospy.Subscriber('/odometry/filtered', Odometry, filtered_callback)

    rate = rospy.Rate(10)

    i = 0
    x = []

    while (i < 200):
        print("True: ",true_pose)
        print("Calculated: ",calculated_pose)
        print("Filtered: ",filtered_pose)
        print()

        cpe = math.sqrt((true_pose[0] - calculated_pose[0])**2 + (true_pose[1] - calculated_pose[1])**2)
        fpe = math.sqrt((true_pose[0] - filtered_pose[0])**2 + (true_pose[1] - filtered_pose[1])**2)
        cy = abs(true_pose[2] - calculated_pose[2])
        fy = abs(true_pose[2] - filtered_pose[2])
        print("Calculated point error: ",cpe)
        print("Filtered point error: ",fpe)
        print("calculated yaw error: ", cy)
        print("filtered yaw error: ", fy)
        print()

        cpe_c = cpe_c + cpe
        fpe_c = fpe_c + fpe
        cy_c = cy_c + cy
        fy_c = fy_c + fy
        print("cumulative calculated point error: ",cpe_c)
        print("cumulative filtered point error: ", fpe_c)
        print("cumulative calculated yaw error: ", cy_c)
        print("cumulative filtered yaw error: ", fy_c)
        print()

        cpe_c_list.append(cpe_c)
        fpe_c_list.append(fpe_c)
        cy_c_list.append(cy_c)
        fy_c_list.append(fy_c)
        x.append(i)

        print(i)
        print()
        
        i = i + 1

        rate.sleep()
    
    plt.plot(x, cpe_c_list, label = "cumulative calculated point error", linestyle = "-")
    plt.plot(x, fpe_c_list, label = "cumulative filtered point error", linestyle = "-")
    plt.legend()
    plt.show()
    plt.plot(x, cy_c_list, label = "cumulative calculated yaw error", linestyle = ":")
    plt.plot(x, fy_c_list, label = "cumulative filtered yaw error", linestyle = ":")
    plt.legend()
    plt.show()

def true_callback(data):
    global true_pose

    true_x  = data.pose.pose.orientation.x
    true_y  = data.pose.pose.orientation.y
    true_z = data.pose.pose.orientation.z
    true_w = data.pose.pose.orientation.w
    true_pose = [data.pose.pose.position.x, data.pose.pose.position.y, euler_from_quaternion([true_x,true_y,true_z,true_w])[2]]

def calculated_callback(data):
    global calculated_pose

    calculated_x  = data.pose.pose.orientation.x
    calculated_y  = data.pose.pose.orientation.y
    calculated_z = data.pose.pose.orientation.z
    calculated_w = data.pose.pose.orientation.w
    calculated_pose = [data.pose.pose.position.x, data.pose.pose.position.y, euler_from_quaternion([calculated_x,calculated_y,calculated_z,calculated_w])[2]]

def filtered_callback(data):
    global filtered_pose

    filtered_x  = data.pose.pose.orientation.x;
    filtered_y  = data.pose.pose.orientation.y;
    filtered_z = data.pose.pose.orientation.z;
    filtered_w = data.pose.pose.orientation.w;
    filtered_pose = [data.pose.pose.position.x, data.pose.pose.position.y, euler_from_quaternion([filtered_x,filtered_y,filtered_z,filtered_w])[2]]

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass