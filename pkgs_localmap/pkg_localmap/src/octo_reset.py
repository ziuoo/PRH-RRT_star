#!/usr/bin/env python3

import rospy as rp
from std_srvs.srv import *
from nav_msgs.msg import *

class OctoReset():
    def __init__(self):
        super(OctoReset, self).__init__()
        self.init_variable()
        self.init_srv()
        self.init_pubsub()
        
        self.main()
        
    def init_variable(self):
        self.prev_lm = OccupancyGrid()

    def init_srv(self):
        rp.wait_for_service('octomap_server/reset')
        
        self.octo_reset = rp.ServiceProxy('octomap_server/reset',Empty)
        
    def init_pubsub(self):
        rp.Subscriber('projected_map', OccupancyGrid, self.cbfnc_octomap)
        
        self.pub_lm = rp.Publisher('/rover/local_map', OccupancyGrid, queue_size = 10)
        
    def cbfnc_octomap(self, _data:OccupancyGrid):
        _lm = _data
        
        if _lm.info.width == 0 and _lm.info.height == 0:
            self.pub_lm.publish(self.prev_lm)
        else:
            self.pub_lm.publish(_lm)
            self.prev_lm = _lm

    def main(self):
        _rate = rp.Rate(100)

        while(1):
            self.octo_reset.call()
            _rate.sleep()

if __name__=='__main__':
    rp.init_node('octo_reset_node', anonymous=False)
    _run = OctoReset()
    rp.spin()