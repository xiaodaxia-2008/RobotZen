#!/usr/bin/python3
# Written by Zen Shawn
import time
from threading import Thread

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QGuiApplication, QIcon, QPainter, QPixmap
from PyQt5.QtWidgets import (QAction, QDoubleSpinBox, QGridLayout, QHBoxLayout,
                             QLabel, QPushButton, QTabWidget, QVBoxLayout,
                             QWidget)

from ..Common import *
from ..Controller import *


class RobotStatePanel(QWidget):
    def __init__(self, controller: Controller, parent: QWidget = None):
        super(RobotStatePanel, self).__init__(parent)
        self.panel_data = RobotStatePanelData(controller)
        self._SetupUI()

    def _SetupUI(self):
        self.top_layout = QVBoxLayout()
        self.joint_state_label = QLabel()
        self.pose_state_label = QLabel()
        self.UpdateState()
        self.top_layout.addWidget(self.joint_state_label)
        self.top_layout.addWidget(self.pose_state_label)
        self.top_layout.addStretch(1)
        self.setLayout(self.top_layout)

    def UpdateState(self):
        self.joint_state_label.setText(self.panel_data.GetJointPositionStr())
        self.pose_state_label.setText(self.panel_data.GetCartesianPoseStr())


class RobotStatePanelData:
    def __init__(self, controller: Controller):
        self.controller = controller

    def GetJointPositionStr(self):
        q = self.controller.GetJointPosition()
        qstr = "Joints: " + " ".join((f"{v:-8.2f}" for v in q))
        return qstr

    def GetCartesianPoseStr(self):
        p = self.controller.GetPose()
        p = TransformToXYZRPY(p)
        pstr = "Pose  : " + " ".join((f"{v:-8.4f}" for v in p))
        return pstr
