import sys

from utilities import Logger

from rclpy.time import Time

from utilities import euler_from_quaternion, calculate_angular_error, calculate_linear_error, Q_ref, R_ref
from rclpy.node import Node
from geometry_msgs.msg import Twist

from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry as odom

from sensor_msgs.msg import Imu
from kalman_filter import kalman_filter

from rclpy import init, spin, spin_once

import numpy as np
import message_filters

rawSensors=0
kalmanFilter=1
#for actual robot
odom_qos=QoSProfile(reliability=2, durability=2, history=1, depth=10)
#for sim
#odom_qos=QoSProfile(reliability=1, durability=2, history=1, depth=10)

class localization(Node):
    
    def __init__(self, type, dt, loggerName="robotPose.csv", loggerHeaders=["odom_x", "odom_y", "imu_ax", "imu_ay", "kf_ax", "kf_ay","kf_vx","kf_w","kf_x", "kf_y","stamp"]):

        super().__init__("localizer")
        loggerName = f"robotPose_{Q_ref}_{R_ref}_demo_final_spiral_no_movement.csv"
        self.loc_logger=Logger( loggerName , loggerHeaders)
        self.pose=None
        
        if type==rawSensors:
            self.initRawSensors()
        elif type==kalmanFilter:
            self.initKalmanfilter(dt)
        else:
            print("We don't have this type for localization", sys.stderr)
            return  

    def initRawSensors(self):
        self.create_subscription(odom, "/odom", self.odom_callback, qos_profile=odom_qos)
        
    def initKalmanfilter(self, dt):
        
        # TODO Part 3: Set up the quantities for the EKF (hint: you will need the functions for the states and measurements)
        #initial state [x, y, th, w,v, vdot]: robot starts at rest at the odom origin
        #(reset odom with /reset_pose on the real robot so this matches)
        x= np.zeros(6)

        #process noise covariance (6x6), starting at 0.5 * identity matrix as explained in the README
        Q= Q_ref * np.eye(6)
        #measurement noise covariance (4x4). starting at 0.5 * identity matrix as explained in the README
        R= R_ref * np.eye(4)
        
        P= np.eye(6)# initial covariance: moderate uncertainty in the initial guess
        
        self.kf=kalman_filter(P,Q,R, x, dt)
        
        # TODO Part 3: Use the odometry and IMU data for the EKF
        self.odom_sub=message_filters.Subscriber(self, odom, "/odom", qos_profile=odom_qos)
        self.imu_sub=message_filters.Subscriber(self, Imu, "/imu", qos_profile=odom_qos)
        
        time_syncher=message_filters.ApproximateTimeSynchronizer([self.odom_sub, self.imu_sub], queue_size=10, slop=0.1)
        time_syncher.registerCallback(self.fusion_callback)
    
    def fusion_callback(self, odom_msg: odom, imu_msg: Imu):
        
        # TODO Part 3: Use the EKF to perform state estimation
        # Take the measurements
        # your measurements are the linear velocity and angular velocity from odom msg
        # and linear acceleration in x and y from the imu msg
        # the kalman filter should do a proper integration to provide x,y and filter ax,ay
        z=np.array([odom_msg.twist.twist.linear.x, # v [m/s]
                    odom_msg.twist.twist.angular.z, # w [rad/s]
                    imu_msg.linear_acceleration.x,  # ax [m/s^2]
                    imu_msg.linear_acceleration.y]) # ay [m/s^2]
        
        # Implement the two steps for estimation
        self.kf.predict() #predict with the motion model

        self.kf.update(z) # correct with odom + IMU measurements
        
        # Get the estimate
        xhat=self.kf.get_states()

        #same format as odom_callback [x, y, th, stamp], but x, y, th come from the EKF
        self.pose=np.array([xhat[0], xhat[1], xhat[2], odom_msg.header.stamp])

        # TODO Part 4: log your data
        #headers: imu_ax, imu_ay, kf_ay, kf_vx, kf_w, kf_x, kf_y, stamp
        #kf_ax = vdot, kf_ay = v*w 
        self.loc_logger.log_values([odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y, z[2], z[3],
                                    xhat[5], xhat[4]*xhat[3],
                                    xhat[4], xhat[3],
                                    xhat[0], xhat[1],
                                    Time.from_msg(odom_msg.header.stamp).nanoseconds])
      
    def odom_callback(self, pose_msg):
        
        self.pose=[ pose_msg.pose.pose.position.x,
                    pose_msg.pose.pose.position.y,
                    euler_from_quaternion(pose_msg.pose.pose.orientation),
                    pose_msg.header.stamp]

    # Return the estimated pose
    def getPose(self):
        return self.pose


if __name__=="__main__":
    
    init()
    
    LOCALIZER=localization()
    
    spin(LOCALIZER)
