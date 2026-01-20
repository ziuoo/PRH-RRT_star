#!/usr/bin/env python3
import os
import sys
import subprocess
import rospy as rp

from std_srvs.srv import *
from PyQt5.QtCore import *
from PyQt5.QtWidgets import *
from PyQt5.QtGui import QIntValidator
from PyQt5 import QtWidgets, uic, QtGui

SHELL_OK = True

#----------------#
class Reset(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['killall -9 gazebo & killall -9 gzserver & killall -9 gzclient'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch pkg_manager manager.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch pkg_globalpath path_publisher.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch pkg_localmap local_map.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch prh_rrt_star prh_rrt_star.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch rh_rrt_star rh_rrt_star.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch rrt_star rrt_star.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch pkg_manager rosbag.launch"'], shell=SHELL_OK)

class roslaunch_manager(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch pkg_manager manager.launch'], shell=SHELL_OK)
        
class roslaunch_manager_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
                
    def run(self):
        subprocess.call(['pkill -f "roslaunch pkg_manager manager.launch"'], shell=SHELL_OK)

class roslaunch_gazebo(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        # subprocess.call(['roslaunch aws_robomaker_hospital_world view_hospital.launch'], shell=SHELL_OK)
        subprocess.call(['roslaunch aws_robomaker_hospital_world play_Seed_17.launch'], shell=SHELL_OK)
        
class roslaunch_gazebo_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
                
    def run(self):
        # subprocess.call(['pkill -f "roslaunch aws_robomaker_hospital_world view_hospital.launch"'], shell=SHELL_OK)
        subprocess.call(['pkill -f "roslaunch aws_robomaker_hospital_world play_Seed_17.launch"'], shell=SHELL_OK)

class roslaunch_rover(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch rover_simul 4wd_rover_1.launch'], shell=SHELL_OK)
        
class roslaunch_rover_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
                
    def run(self):
        subprocess.call(['pkill -f "roslaunch rover_simul 4wd_rover_1.launch"'], shell=SHELL_OK)
        
class roslaunch_gpp(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch pkg_globalpath path_publisher.launch'], shell=SHELL_OK)
        
class roslaunch_gpp_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['pkill -f "roslaunch pkg_globalpath path_publisher.launch"'], shell=SHELL_OK)

        
class roslaunch_controller(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch pkg_controller controller.launch'], shell=SHELL_OK)
        
class roslaunch_controller_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['pkill -f "roslaunch pkg_controller controller.launch"'], shell=SHELL_OK)
        
class roslaunch_localmap(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch pkg_localmap local_map.launch'], shell=SHELL_OK)
        
class roslaunch_localmap_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['pkill -f "roslaunch pkg_localmap local_map.launch"'], shell=SHELL_OK)
        

class roslaunch_prhrrt(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch prh_rrt_star prh_rrt_star.launch'], shell=SHELL_OK)
        
class roslaunch_prhrrt_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['pkill -f "roslaunch prh_rrt_star prh_rrt_star.launch"'], shell=SHELL_OK)
        
class roslaunch_rhrrt(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch rh_rrt_star rh_rrt_star.launch'], shell=SHELL_OK)
        
class roslaunch_rhrrt_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['pkill -f "roslaunch rh_rrt_star rh_rrt_star.launch"'], shell=SHELL_OK)
        
class roslaunch_rrt(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch rrt_star rrt_star.launch'], shell=SHELL_OK)
        
class roslaunch_rrt_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        subprocess.call(['pkill -f "roslaunch rrt_star rrt_star.launch"'], shell=SHELL_OK)
        


class roslaunch_rviz(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['rviz -d $(rospack find pkg_manager)/rover_sim.rviz'], shell=SHELL_OK)
        
class roslaunch_rqt(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['rqt'], shell=SHELL_OK)
        
class rosservice_reset(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['rosservice call /gazebo/reset_world'], shell=SHELL_OK)

class rosservice_go(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['rosservice call /move True'], shell=SHELL_OK)

class rosservice_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['rosservice call /move False'], shell=SHELL_OK)

class rosbag_record_start(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['roslaunch pkg_manager rosbag.launch'], shell=SHELL_OK)

class rosbag_record_stop(QThread):
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent

    def run(self):
        subprocess.call(['pkill -f "roslaunch pkg_manager rosbag.launch"'], shell=SHELL_OK)

class WindowClass(QDialog) :
    def __init__(self) :
        super().__init__()
        os.chdir(os.path.dirname(os.path.abspath(__file__)))
        file_name = "rrt_exp.ui"
        work_dir = os.path.dirname(os.path.realpath(__file__))
        ui_file_path = os.path.join(work_dir, file_name)
        uic.loadUi(ui_file_path, self)

        self.init_gui_service()

        self.setStyleSheet("background-color: #FFFFFF;")
        
        self.setWindowTitle('Experiment control panel')
        
        self.setFixedSize(self.size())
        
        self.btn_gazebo.setStyleSheet("background-color: #f5f5f5;")
        self.btn_gazebo.clicked.connect(self.fnc_gazebo)
        
        self.btn_rover.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rover.clicked.connect(self.fnc_rover)

        self.btn_gpp.setStyleSheet("background-color: #f5f5f5;")
        self.btn_gpp.clicked.connect(self.fnc_gpp)

        self.btn_manager.setStyleSheet("background-color: #f5f5f5;")
        self.btn_manager.clicked.connect(self.fnc_manager)

        self.btn_controller.setStyleSheet("background-color: #f5f5f5;")
        self.btn_controller.clicked.connect(self.fnc_controller)

        self.btn_localmap.setStyleSheet("background-color: #f5f5f5;")
        self.btn_localmap.clicked.connect(self.fnc_localmap)
        
        self.btn_prhrrt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_prhrrt.clicked.connect(self.fnc_prhrrt)
        
        self.btn_rhrrt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rhrrt.clicked.connect(self.fnc_rhrrt)
        
        self.btn_rrt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rrt.clicked.connect(self.fnc_rrt)
        

        self.btn_rviz.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rviz.clicked.connect(self.fnc_rviz)
        
        self.btn_rqt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rqt.clicked.connect(self.fnc_rqt)

        self.btn_go.setStyleSheet("background-color: #f5f5f5;")
        self.btn_go.clicked.connect(self.fnc_go)

        self.btn_stop.setStyleSheet("background-color: #f5f5f5;")
        self.btn_stop.clicked.connect(self.fnc_stop)

        self.btn_reset.setStyleSheet("background-color: #BC8F8F;")
        self.btn_reset.clicked.connect(self.fnc_reset)
        
        self.btn_shutdown.setStyleSheet("background-color: #fa8072;")
        self.btn_shutdown.clicked.connect(self.fnc_shutdown)

        self.btn_rosbag.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rosbag.clicked.connect(self.fnc_rosbag)

    ######################################## functions ########################################
    #### service ####
    def init_gui_service(self):
        pass
        
    #=============#
    def fnc_shutdown(self):
        t = Reset(self)
        t.start()
        timer = QTimer(self)
        timer.singleShot(1000, self.reset_reset_color)
            
    def reset_reset_color(self):
        self.btn_gazebo.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rover.setStyleSheet("background-color: #f5f5f5;")
        self.btn_manager.setStyleSheet("background-color: #f5f5f5;")
        self.btn_localmap.setStyleSheet("background-color: #f5f5f5;")
        self.btn_gpp.setStyleSheet("background-color: #f5f5f5;")
        self.btn_go.setStyleSheet("background-color: #f5f5f5;")
        self.btn_stop.setStyleSheet("background-color: #f5f5f5;")
        self.btn_prhrrt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rhrrt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_rrt.setStyleSheet("background-color: #f5f5f5;")
        self.btn_controller.setStyleSheet("background-color: #f5f5f5;")


    def fnc_gazebo(self):
        if self.btn_gazebo.styleSheet() == "background-color: #f5f5f5;":
            self.btn_gazebo.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_gazebo(self)
            t.start()
        else:
            self.btn_gazebo.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_gazebo_stop(self)
            t.start()
            
    def fnc_rover(self):
        if self.btn_rover.styleSheet() == "background-color: #f5f5f5;":
            self.btn_rover.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_rover(self)
            t.start()
        else:
            self.btn_rover.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_rover_stop(self)
            t.start()

    def fnc_manager(self):
        if self.btn_manager.styleSheet() == "background-color: #f5f5f5;":
            self.btn_manager.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_manager(self)
            t.start()
        else:
            self.btn_manager.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_manager_stop(self)
            t.start()

    def fnc_gpp(self):
        if self.btn_gpp.styleSheet() == "background-color: #f5f5f5;":
            self.btn_gpp.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_gpp(self)
            t.start()
        else:
            self.btn_gpp.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_gpp_stop(self)
            t.start()

    def fnc_controller(self):
        if self.btn_controller.styleSheet() == "background-color: #f5f5f5;":
            self.btn_controller.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_controller(self)
            t.start()
        else:
            self.btn_controller.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_controller_stop(self)
            t.start()

    def fnc_localmap(self):
        if self.btn_localmap.styleSheet() == "background-color: #f5f5f5;":
            self.btn_localmap.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_localmap(self)
            t.start()
        else:
            self.btn_localmap.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_localmap_stop(self)
            t.start()
            
    def fnc_prhrrt(self):
        if self.btn_prhrrt.styleSheet() == "background-color: #f5f5f5;":
            self.btn_prhrrt.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_prhrrt(self)
            t.start()
        else:
            self.btn_prhrrt.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_prhrrt_stop(self)
            t.start()
            
    def fnc_rhrrt(self):
        if self.btn_rhrrt.styleSheet() == "background-color: #f5f5f5;":
            self.btn_rhrrt.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_rhrrt(self)
            t.start()
        else:
            self.btn_rhrrt.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_rhrrt_stop(self)
            t.start()
            
    def fnc_rrt(self):
        if self.btn_rrt.styleSheet() == "background-color: #f5f5f5;":
            self.btn_rrt.setStyleSheet("background-color: #85D8FF;")
            t = roslaunch_rrt(self)
            t.start()
        else:
            self.btn_rrt.setStyleSheet("background-color: #f5f5f5;")
            t = roslaunch_rrt_stop(self)
            t.start()

    def fnc_rosbag(self):
        if self.btn_rosbag.styleSheet() == "background-color: #f5f5f5;":
            self.btn_rosbag.setStyleSheet("background-color: #85D8FF;")
            t = rosbag_record_start(self)
            t.start()
        else:
            self.btn_rosbag.setStyleSheet("background-color: #f5f5f5;")
            t = rosbag_record_stop(self)
            t.start()
    
    def fnc_go(self):
        t = rosservice_go(self)
        t.start()

    def fnc_stop(self):
        t = rosservice_stop(self)
        t.start()
    
    def fnc_rviz(self):
        t = roslaunch_rviz(self)
        t.start()
        
    def fnc_rqt(self):
        t = roslaunch_rqt(self)
        t.start()
    
    def fnc_reset(self):
        t = rosservice_reset(self)
        t.start()

if __name__ == "__main__" :
    rp.init_node('gui_node', anonymous=False)
    app = QApplication(sys.argv)
    myWindow = WindowClass() 

    myWindow.show()
    app.exec_()