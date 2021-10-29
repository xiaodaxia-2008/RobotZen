#!/usr/bin/python3
# Written by Zen Shawn
import time
from threading import Thread
from PyQt5.QtCore import Qt, QMargins
from PyQt5.QtGui import QGuiApplication, QIcon, QPainter, QPixmap
from PyQt5.QtWidgets import (QAction, QApplication, QComboBox, QDesktopWidget,
                             QFileDialog, QHBoxLayout, QHeaderView, QLabel,
                             QLineEdit, QMainWindow, QPushButton,
                             QSplashScreen, QSplitter, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget, QTabWidget, QGridLayout, QDoubleSpinBox)

from ..Controller import *
from ..Common import *


class RobotJogPanel(QWidget):
    def __init__(self, controller: Controller, parent: QWidget = None):
        super(RobotJogPanel, self).__init__(parent)
        self.controller: Controller = controller
        self.press_btn = False
        self.joint_step_value = 0.5  # jog joint space step
        self.cart_step_value = 0.01  # jog cartesian position step
        self.jog_in_joint_space = True
        self._SetUI()

    def _SetUI(self):
        self._InitJointSpaceJogLayout()
        self._InitCartesianSpaceJogLayout()

        layout = QVBoxLayout()

        space_widget = QComboBox()
        space_widget.addItems(["Joint Space", "Cartesian Space"])
        space_widget.currentIndexChanged.connect(
            lambda: self.SetJogSpace(space_widget.currentIndex() == 0))
        layout.addWidget(space_widget)

        step_widget = QDoubleSpinBox(self)
        step_widget.setRange(0.001, 10.0)
        step_widget.setDecimals(3)
        step_widget.setValue(self.joint_step_value)
        step_widget.setSingleStep(0.1)
        step_widget.valueChanged.connect(
            lambda: self.SetJogStepValue(step_widget.value()))
        self.step_widet = step_widget
        layout.addWidget(step_widget)
        self.top_layout = layout
        self.setLayout(layout)
        self.SetJogSpace(True)

    def _InitJointSpaceJogLayout(self):
        layout = QGridLayout()
        for i in range(self.controller.GetDoF()):
            btn = QPushButton(text=f"J{i+1}+")
            btn.pressed.connect(lambda i=i: self._JogStart(i, True))
            btn.released.connect(lambda: self._JogStop())
            btn.setMaximumWidth(300)
            layout.addWidget(btn, i, 0)
            btn = QPushButton(text=f"J{i+1}-")
            btn.pressed.connect(lambda i=i: self._JogStart(i, False))
            btn.released.connect(lambda: self._JogStop())
            btn.setMaximumWidth(300)
            layout.addWidget(btn, i, 1)
        self.jog_joint_widget = QWidget()
        self.jog_joint_widget.setLayout(layout)

    def _InitCartesianSpaceJogLayout(self):
        layout = QGridLayout()
        lbls = ("X", "Y", "Z", "Rx", "Ry", "Rz")
        for i in range(6):
            btn = QPushButton(text=f"{lbls[i]}+")
            btn.pressed.connect(lambda i=i: self._JogStart(i, True))
            btn.released.connect(lambda: self._JogStop())
            layout.addWidget(btn, i, 0)
            btn = QPushButton(text=f"{lbls[i]}-")
            btn.pressed.connect(lambda i=i: self._JogStart(i, False))
            btn.released.connect(lambda: self._JogStop())
            layout.addWidget(btn, i, 1)
        self.jog_cartesian_widget = QWidget()
        self.jog_cartesian_widget.setLayout(layout)

    def SetJogStepValue(self, v: float):
        if self.jog_in_joint_space:
            self.joint_step_value = v
        else:
            self.cart_step_value = v

    def SetJogSpace(self, v: bool):
        """Set jog space

        Args:
            v (bool): if true, jog in joint space, else in cartesian space
        """
        self.jog_in_joint_space = v
        if v:
            # TODO: fix bug: switch to jog joint the button text not changed
            logger.info("Set to jog in joint space")
            self.top_layout.removeWidget(self.jog_cartesian_widget)
            self.top_layout.addWidget(self.jog_joint_widget)
            self.jog_cartesian_widget.setVisible(False)
            self.jog_joint_widget.setVisible(True)
            self.step_widet.setValue(self.joint_step_value)
            self.step_widet.setSingleStep(0.1)
        else:
            logger.info("Set to jog in cartesian space")
            self.top_layout.removeWidget(self.jog_joint_widget)
            self.top_layout.addWidget(self.jog_cartesian_widget)
            self.jog_joint_widget.setVisible(False)
            self.jog_cartesian_widget.setVisible(True)
            self.step_widet.setValue(self.cart_step_value)
            self.step_widet.setSingleStep(0.001)

    def _JogStart(self, joint_idx: int, direction: bool):
        self.press_btn = True
        Thread(target=self._UpdateJogPosition,
               args=(joint_idx, direction)).start()

    def _JogStop(self):
        self.press_btn = False

    def _UpdateJogPosition(self, idx: int, direction: bool):
        while self.press_btn:
            q = self.controller.GetJointPosition()
            if self.jog_in_joint_space:
                step = (-1., 1.)[direction] * self.joint_step_value
                q[idx] += step
            else:
                pose = self.controller.GetPose()
                if idx < 3:
                    step = (-1., 1.)[direction] * self.cart_step_value
                    pose[idx, 3] += step
                    q = self.controller.IK(pose)
                else:
                    step = (-1., 1.)[direction] * self.joint_step_value
                    xyzrpy = TransformToXYZRPY(pose)
                    xyzrpy[idx] += np.deg2rad(step)
                    q = self.controller.IK(XYZRPYToTransform(xyzrpy))
                logger.debug(f"q: {q}")
            if q is not None:
                self.controller._ServoJ(q)
            time.sleep(0.01)
