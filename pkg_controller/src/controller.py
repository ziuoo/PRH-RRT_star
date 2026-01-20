#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import numpy as np

from state_msgs.msg import VehicleState
from std_msgs.msg import Int8
from std_srvs.srv import SetBool, SetBoolResponse
from geometry_msgs.msg import Twist, TwistStamped

class Controller:
    def __init__(self): 
        super(Controller).__init__()
        self.init_variable()
        self.init_pubsub()
        self.init_srv()

        self.main()
            
    def init_variable(self):
        self.b_go = False
        self.b_odom = False
        self.b_cmd = False
        
        self.vehicle_state = VehicleState()
        self.des_cmd = Twist()
        
        self.f_iterm = .0
    
    def init_pubsub(self):

        rospy.Subscriber('/rover/state', VehicleState, self.cb_odom)
        rospy.Subscriber('/rover/cmd', Twist, self.cb_cmd)
        
        self.pub_cmd_ = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        
    def init_srv(self):
        rospy.Service('/move', SetBool, self.fnc_move)     
    
    # Callback function
    def cb_odom(self, data: VehicleState):
        self.vehicle_state = data
        self.b_odom = True
        
    def cb_cmd(self, data:Twist):
        self.des_cmd = data
        self.b_cmd = True
        
    def fnc_move(self, request):
        self.b_go = request.data
        response = SetBoolResponse()
        response.success = True
        response.message = "OK"
        
        return response
    
    def check_ang_pi(self, _ang): # angle limit -pi ~ pi
        if abs(_ang) > np.pi:
            if _ang > 0:
                _ang -= 2 * np.pi
            elif _ang < 0:
                _ang += 2 * np.pi
            else:
                _ang = _ang
        return _ang
    
    def fnc_saturation(self, _value, _limit):
        if abs(_value) > _limit:
            if _value > 0:
                _value = _limit
            else:
                _value = -_limit
                
        return _value


    # main loop
    def main(self): 
        _ctrl_msg = Twist()
        _rate = rospy.Rate(100)
        
        # Tunung parameter
        _kp_vel = 0.7
        _kp_yaw = 6.0
        _ki_yaw = 0.01
        _dt = 0.01
        
        while not rospy.is_shutdown():

            if self.b_go == False:

                _ctrl_msg.linear.x = 0
                _ctrl_msg.angular.z = 0
                
                self.pub_cmd_.publish(_ctrl_msg)
                
            elif self.b_go == True and self.b_odom and self.b_cmd:

                # v_x
                _ctrl_msg.linear.x = self.des_cmd.linear.x

                # yawrate
                _e = (self.des_cmd.angular.z - self.vehicle_state.pose.orientation.z)
                _e = self.check_ang_pi(_e)
                
                # self.f_iterm += _e * _dt
                
                # self.f_iterm = self.fnc_saturation(self.f_iterm, np.deg2rad(30))
                
                # _u = _kp_yaw * _e + _ki_yaw  * self.f_iterm
                _u = _kp_yaw * _e
                _u = self.check_ang_pi(_u)
                # _u = self.fnc_saturation(_u, np.deg2rad(40))
                _ctrl_msg.angular.z = _u
                    
                    
                if abs(_ctrl_msg.angular.z) < np.deg2rad(1):
                    _ctrl_msg.angular.z = 0
                    
                self.pub_cmd_.publish(_ctrl_msg)
                
            _rate.sleep()

if __name__ == '__main__':
    try:
        rospy.init_node('controller_node', anonymous= False)

        auto_driving = Controller()
        
        rospy.spin()

    except rospy.ROSInterruptException:
        pass