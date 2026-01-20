#!/usr/bin/env python3
import os
import sys
import subprocess
import time

from PyQt5.QtCore import *
from PyQt5.QtWidgets import *
from PyQt5.QtGui import QFont

SHELL_OK = True

# ROS 환경 설정 (master 없이도 실행 가능하도록)
os.environ['ROS_MASTER_URI'] = 'http://localhost:11311'
os.environ['ROS_HOSTNAME'] = 'localhost'

class AutoStartSequence(QThread):
    """시드 번호를 받아서 순차적으로 launch 파일을 실행"""
    progress_signal = pyqtSignal(str)
    
    def __init__(self, parent, seed_number):
        super().__init__(parent)
        self.parent = parent
        self.seed_number = seed_number
        self.is_running = True
        
    def run(self):
        try:
            launches = [
                f'roslaunch aws_robomaker_hospital_world play_Seed_{self.seed_number}.launch',
                'roslaunch pkg_globalpath path_publisher.launch',
                'roslaunch pkg_localmap local_map.launch',
                'roslaunch pkg_manager manager.launch',
                'roslaunch pkg_controller controller.launch',
                'roslaunch prh_rrt_star prh_rrt_star.launch'
            ]
            
            launch_names = [
                f'play_Seed_{self.seed_number}.launch',
                'path_publisher.launch',
                'local_map.launch',
                'manager.launch',
                'controller.launch',
                'prh_rrt_star.launch'
            ]
            
            for i, (launch_cmd, name) in enumerate(zip(launches, launch_names)):
                if not self.is_running:
                    break
                self.progress_signal.emit(f'Starting: {name}...')
                subprocess.Popen(launch_cmd, shell=SHELL_OK)
                time.sleep(5)  # 각 launch 사이에 5초 대기
            
            self.progress_signal.emit('All launches started!')
        except Exception as e:
            self.progress_signal.emit(f'Error: {e}')
    
    def stop_all(self):
        self.is_running = False

class AutoStopSequence(QThread):
    """모든 launch 프로세스 종료"""
    progress_signal = pyqtSignal(str)
    
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        try:
            self.progress_signal.emit('Stopping all processes...')
            subprocess.call(['pkill -f "play_Seed_"'], shell=SHELL_OK)
            time.sleep(0.5)
            subprocess.call(['pkill -f "roslaunch pkg_globalpath path_publisher.launch"'], shell=SHELL_OK)
            time.sleep(0.5)
            subprocess.call(['pkill -f "roslaunch pkg_localmap local_map.launch"'], shell=SHELL_OK)
            time.sleep(0.5)
            subprocess.call(['pkill -f "roslaunch pkg_manager manager.launch"'], shell=SHELL_OK)
            time.sleep(0.5)
            subprocess.call(['pkill -f "roslaunch pkg_controller controller.launch"'], shell=SHELL_OK)
            time.sleep(0.5)
            subprocess.call(['pkill -f "roslaunch prh_rrt_star prh_rrt_star.launch"'], shell=SHELL_OK)
            self.progress_signal.emit('All processes stopped')
        except Exception as e:
            self.progress_signal.emit(f'Error stopping: {e}')

class RvizLauncher(QThread):
    """Rviz 실행"""
    progress_signal = pyqtSignal(str)
    
    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        
    def run(self):
        try:
            self.progress_signal.emit('Launching Rviz...')
            subprocess.Popen(['rviz -d $(rospack find pkg_manager)/rover_sim.rviz'], shell=SHELL_OK)
            self.progress_signal.emit('Rviz launched')
        except Exception as e:
            self.progress_signal.emit(f'Error launching Rviz: {e}')

class AutoLauncherWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.auto_start_thread = None
        self.auto_stop_thread = None
        self.rviz_thread = None
        self.init_ui()
        
    def init_ui(self):
        """UI 초기화"""
        self.setWindowTitle('Auto Launch Control Panel')
        self.setGeometry(100, 100, 500, 300)
        self.setStyleSheet("background-color: #FFFFFF;")
        self.setFixedSize(500, 300)
        
        # 메인 레이아웃
        main_layout = QVBoxLayout()
        main_layout.setSpacing(15)
        main_layout.setContentsMargins(30, 30, 30, 30)
        
        # 제목 라벨
        title_label = QLabel('Experiment Auto Launcher')
        title_font = QFont()
        title_font.setPointSize(16)
        title_font.setBold(True)
        title_label.setFont(title_font)
        title_label.setAlignment(Qt.AlignCenter)
        main_layout.addWidget(title_label)
        
        # 구분선
        line1 = QFrame()
        line1.setFrameShape(QFrame.HLine)
        line1.setFrameShadow(QFrame.Sunken)
        main_layout.addWidget(line1)
        
        # Seed 번호 입력 섹션
        seed_layout = QHBoxLayout()
        seed_label = QLabel('Seed Number:')
        seed_label.setMinimumWidth(120)
        seed_font = QFont()
        seed_font.setPointSize(11)
        seed_label.setFont(seed_font)
        
        self.seed_input = QSpinBox()
        self.seed_input.setMinimum(0)
        self.seed_input.setMaximum(9999)
        self.seed_input.setValue(0)
        self.seed_input.setMinimumHeight(35)
        self.seed_input.setStyleSheet("""
            QSpinBox {
                padding: 5px; 
                border: 2px solid #cccccc; 
                border-radius: 5px;
                font-size: 12px;
            }
            QSpinBox:focus {
                border: 2px solid #2196F3;
            }
        """)
        seed_layout.addWidget(seed_label)
        seed_layout.addWidget(self.seed_input)
        seed_layout.addStretch()
        main_layout.addLayout(seed_layout)
        
        # 버튼 섹션
        button_layout = QHBoxLayout()
        button_layout.setSpacing(10)
        
        # Start 버튼
        self.btn_start = QPushButton('Start')
        self.btn_start.setMinimumHeight(45)
        self.btn_start.setMinimumWidth(120)
        self.btn_start.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                border: none;
                border-radius: 5px;
                font-weight: bold;
                font-size: 13px;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
            QPushButton:pressed {
                background-color: #3d8b40;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        self.btn_start.clicked.connect(self.fnc_start)
        button_layout.addWidget(self.btn_start)
        
        # Stop 버튼
        self.btn_stop = QPushButton('Stop')
        self.btn_stop.setMinimumHeight(45)
        self.btn_stop.setMinimumWidth(120)
        self.btn_stop.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                border: none;
                border-radius: 5px;
                font-weight: bold;
                font-size: 13px;
            }
            QPushButton:hover {
                background-color: #da190b;
            }
            QPushButton:pressed {
                background-color: #c71504;
            }
        """)
        self.btn_stop.clicked.connect(self.fnc_stop)
        button_layout.addWidget(self.btn_stop)
        
        # Rviz 버튼
        self.btn_rviz = QPushButton('Rviz')
        self.btn_rviz.setMinimumHeight(45)
        self.btn_rviz.setMinimumWidth(120)
        self.btn_rviz.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                border: none;
                border-radius: 5px;
                font-weight: bold;
                font-size: 13px;
            }
            QPushButton:hover {
                background-color: #0b7dda;
            }
            QPushButton:pressed {
                background-color: #0a62cc;
            }
        """)
        self.btn_rviz.clicked.connect(self.fnc_rviz)
        button_layout.addWidget(self.btn_rviz)
        
        main_layout.addLayout(button_layout)
        
        # 구분선
        line2 = QFrame()
        line2.setFrameShape(QFrame.HLine)
        line2.setFrameShadow(QFrame.Sunken)
        main_layout.addWidget(line2)
        
        # 상태 라벨
        self.status_label = QLabel('Status: Ready')
        status_font = QFont()
        status_font.setPointSize(10)
        self.status_label.setFont(status_font)
        self.status_label.setStyleSheet("color: #333333; background-color: #f5f5f5; padding: 10px; border-radius: 3px;")
        self.status_label.setAlignment(Qt.AlignCenter)
        main_layout.addWidget(self.status_label)
        
        main_layout.addStretch()
        self.setLayout(main_layout)
        
    def fnc_start(self):
        """Start 버튼 클릭 시 모든 launch 파일 순차 실행"""
        seed_num = self.seed_input.value()
        
        # UI 업데이트
        self.btn_start.setEnabled(False)
        self.seed_input.setEnabled(False)
        self.update_status(f'Starting launches with Seed {seed_num}...')
        
        # AutoStartSequence 스레드 시작
        self.auto_start_thread = AutoStartSequence(self, seed_num)
        self.auto_start_thread.progress_signal.connect(self.update_status)
        self.auto_start_thread.start()
        
    def fnc_stop(self):
        """Stop 버튼 클릭 시 모든 프로세스 종료"""
        if self.auto_start_thread:
            self.auto_start_thread.stop_all()
        
        self.auto_stop_thread = AutoStopSequence(self)
        self.auto_stop_thread.progress_signal.connect(self.update_status)
        self.auto_stop_thread.finished.connect(self.on_stop_finished)
        self.auto_stop_thread.start()
        
    def fnc_rviz(self):
        """Rviz 실행"""
        self.rviz_thread = RvizLauncher(self)
        self.rviz_thread.progress_signal.connect(self.update_status)
        self.rviz_thread.start()
        
    def update_status(self, message):
        """상태 메시지 업데이트"""
        self.status_label.setText(f'Status: {message}')
        
    def on_stop_finished(self):
        """Stop 완료 후 UI 업데이트"""
        self.btn_start.setEnabled(True)
        self.seed_input.setEnabled(True)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = AutoLauncherWindow()
    window.show()
    sys.exit(app.exec_())
