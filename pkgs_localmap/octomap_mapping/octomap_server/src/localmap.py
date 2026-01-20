#!/usr/bin/env python3

import rospy as rp
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Empty

class local_map:
    def __init__(self):
        super(local_map, self).__init__()
        self.init_variable()
        self.init_pubsub()
        self.init_srv()
        self.fnc_main()


    def init_variable(self):
        self.data_ready = False

        self.subscrib = rp.get_param('~subscrib')
        self.publish = rp.get_param('~publish')
        self.service = rp.get_param('~service')


    def init_pubsub(self):
        # rp.Subscriber('/projected_map', OccupancyGrid, self.cbfnc_projected_map)
        # self.LocalMap_pub = rp.Publisher('/LocalMap', OccupancyGrid, queue_size = 1)
        rp.Subscriber(self.subscrib, OccupancyGrid, self.cbfnc_projected_map)
        self.LocalMap_pub = rp.Publisher(self.publish, OccupancyGrid, queue_size = 1)

    
    def init_srv(self):
        # rp.wait_for_service('octomap_server/reset')
        # self.srv_reset = rp.ServiceProxy('octomap_server/reset',Empty)
        rp.wait_for_service(self.service)
        self.srv_reset = rp.ServiceProxy(self.service,Empty)

### ========================================================================================== ###

    def cbfnc_projected_map(self, data:OccupancyGrid):
        self.map_data = data
        self.data_ready = True

    def fnc_reset_map(self):
        self.srv_reset.call()
        
    def fnc_main(self):
        
        _rate = rp.Rate(100)
        Localmap = OccupancyGrid()

        while not rp.is_shutdown():
            if self.data_ready:
                self.fnc_reset_map()
                Localmap.header = self.map_data.header
                Localmap.info = self.map_data.info

                if Localmap.info.height == 0 :
                    pass
                else:
                    Localmap.data = self.map_data.data
                    self.LocalMap_pub.publish(Localmap)
                
                _rate.sleep()
                

if __name__ == '__main__':
    try:
        rp.init_node('LocalMap', anonymous=False)
        local_map()
        rp.spin()
    except rp.ROSInterruptException:
        pass
