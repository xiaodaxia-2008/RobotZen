#!/usr/bin/python3
import logging
import os
import sys
import time

import IPython
import numpy as np
import vtk
from path import Path
from PyQt5.QtCore import QModelIndex, QSize, Qt
from PyQt5.QtCore import pyqtSignal as Signal
from PyQt5.QtCore import pyqtSlot as Slot
from PyQt5.QtGui import QCloseEvent, QGuiApplication, QIcon, QPainter, QPixmap
from PyQt5.QtWidgets import (QAction, QApplication, QComboBox, QDesktopWidget,
                             QDockWidget, QFileDialog, QHBoxLayout,
                             QHeaderView, QLabel, QLineEdit, QMainWindow,
                             QPushButton, QSplashScreen, QSplitter,
                             QTableWidget, QTableWidgetItem, QTabWidget,
                             QTreeWidget, QTreeWidgetItem, QVBoxLayout,
                             QWidget)
from traitlets.config import Config
from vtk.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor

from ..Common import ZenLogger
from ..Controller import *
from ..SceneGraph.RobotModel import LoadMesh, RobotModel
from ..SceneGraph.SceneGraph import BaseNode, NodeType, RenderNode
from .ActorContext import ActorManageContextMenu
from .RobotJogPanel import RobotJogPanel
from .RobotStatePanel import RobotStatePanel

ZenLogger(console_log_level=ZenLogger.INFO)
logger = ZenLogger.get_logger(__name__)

IPYTHONCONFIG = Config()
IPYTHONCONFIG.InteractiveShellApp.exec_lines = [
    'import numpy as np',
    "np.set_printoptions(precision=4, suppress=True)"
]
IPYTHONCONFIG.InteractiveShellApp.gui = 'qt'
IPYTHONCONFIG.InteractiveShellApp.matplotlib = 'qt'
IPYTHONCONFIG.InteractiveShell.banner1 = "\nWelcome to RobotZen interactive shell\n"


class MainWindow(QMainWindow):
    """
            RobotZen
    |----------------------------|
    |file|tools|                 |
    |----------------------------|
    | s |                        |
    | i |                        |
    | d |                        |
    | e |      canvas            |
    | b |                        |
    | a |                        |
    | r |                        |
    ------------------------------
    | status                     |
    ------------------------------

    TODO:
    Only GUI code should be kept here.

    Features:
    - add mesh visual node from obj/stl mesh file
    - scene graph tree
    - robot simulation support

    Next:
    - Fix robot FK/IK problem

    Plan:
    - select a visual node
    - pop up visual node property after selected
    - delete selected visual node
    - insert simple geometry visual node
    """
    LOGGER_COLORS = {logging.DEBUG: "grey", logging.INFO: "green",
                     logging.ERROR: "red", logging.WARNING: "yellow"}
    status_signal = Signal(str, int, name="status message")
    robot_target = Signal(np.ndarray, name="robot target joint positions")

    def __init__(self):
        super(MainWindow, self).__init__()
        self.setWindowTitle('RobotZen')
        self.setWindowIcon(QIcon('Resources/Robot.png'))
        self.setContextMenuPolicy(Qt.CustomContextMenu)
        size = QGuiApplication.primaryScreen().availableSize()
        self.setGeometry(0, 0, size.width() // 2, size.height() // 2)

        # data
        self.controller = None
        self.render_node = None  # scene graph base node
        self.InitializeVTKRenderWindow()

        # Menu
        self.menu = self.menuBar()
        file_menu = self.menu.addMenu("File")

        # Open file
        open_action = QAction("Open", self)
        open_action.setShortcut("Ctrl+O")
        open_action.triggered.connect(self.OpenFile)
        file_menu.addAction(open_action)

        # Exit QAction
        exit_action = QAction("Exit", self)
        exit_action.setShortcut("Ctrl+Q")
        exit_action.triggered.connect(lambda: QApplication.quit())
        file_menu.addAction(exit_action)

        geom_menu = self.menu.addMenu("Creation")
        sphere = QAction("Sphere", self)
        sphere.triggered.connect(lambda: logger.error("Not implemented!"))
        geom_menu.addAction(sphere)

        debug_menu = self.menu.addMenu("Debug")
        debug = QAction("Embed", self)
        debug.setShortcut("Ctrl+D")
        # user_ns = {"window": self}
        user_ns = locals()
        debug.triggered.connect(
            lambda: IPython.start_ipython(user_ns=user_ns, config=IPYTHONCONFIG))
        debug_menu.addAction(debug)

        # tool bar
        tb = self.addToolBar("ToolBar")
        tb.setIconSize(QSize(35, 35))
        tb.setFixedHeight(30)
        tb.addAction(QIcon("Resources/RobotControlPanel.png"), "RobotControl")
        tb.actionTriggered[QAction].connect(self.ToolBarHandle)

        # central zone
        splitter = QSplitter(Qt.Horizontal)

        # side bar
        self.sidebar = SideBar(self.status_signal, self)
        splitter.addWidget(self.sidebar)
        splitter.addWidget(self.iren)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 7)
        self.setCentralWidget(splitter)
        self.iren.Initialize()
        self.iren.Start()

        # timer
        self.startTimer(500)

        # modular panels
        self.robot_control_panel = None
        self.show_robot_control_panel = False

        self.status = self.statusBar()
        self.status_lbl = QLabel()
        # self.status.addPermanentWidget(self.status_lbl)
        self.status.addWidget(self.status_lbl)
        self.status_signal.connect(self.UpdateStatusBarMsg)
        self.status_signal.emit('ready', logging.INFO)
        self.controller = None

    def timerEvent(self, evt) -> None:
        self.iren.Render()

    def OpenFile(self):
        mesh_ext = set([".obj", ".stl", '.dae', '.ply'])
        robot_ext = set([".urdf", ".rvdf"])
        points_ext = set([".txt", ".npy"])
        fpath = QFileDialog.getOpenFileName(caption="Select a file",
                                            directory=".",
                                            filter="Urdf(*.urdf);;Mesh(*.obj *.stl);;PointCloud(*.npy *.txt);;All(*)")[0]
        fpath = Path(fpath)
        if not fpath:
            return
        if Path(fpath).suffix in mesh_ext:
            _ = BaseNode(fpath.stem, LoadMesh(fpath), self.render_node)
            self.status_signal.emit(
                f"{fpath} has been loaded", logging.INFO)
        elif Path(fpath).suffix in robot_ext:
            self.robot = RobotModel(fpath)
            self.robot.root_node.AttachTo(self.render_node)
            self.status_signal.emit(
                f"{self.robot.robot_tree.GetName()} has been loaded", logging.INFO)
            self.controller = Controller(self.robot)
            self.controller.singal_robot_state_change.connect(self.iren.Render)

        elif Path(fpath).suffix in points_ext:
            try:
                pos = np.loadtxt(fpath)
                if pos.shape[1] == 3:
                    # TODO: Load point clouds
                    pass
                else:
                    self.status_signal.emit(
                        f"{fpath} can not be paresed as Nx3 array!", logging.ERROR)
            except Exception as e:
                self.status_signal.emit(
                    f"{fpath} can not be paresed as Nx3 array!", logging.ERROR)
        self.iren.Render()
        self.sidebar.UpdateModelTree()

    def ToggleRobotControlPanel(self):
        if self.controller and not self.robot_control_panel:
            layout = QVBoxLayout()
            robot_state_panel = RobotStatePanel(self.controller)
            robot_jog_panel = RobotJogPanel(self.controller)
            self.controller.singal_robot_state_change.connect(
                robot_state_panel.UpdateState)
            layout.addWidget(robot_state_panel)
            layout.addSpacing(1)
            layout.addWidget(robot_jog_panel)
            layout.addSpacing(1)
            btn_random = QPushButton("Random")
            btn_random.clicked.connect(self.controller.RandomState)
            btn_home = QPushButton("Home")
            btn_home.clicked.connect(
                lambda: self.controller.MoveJ(self.controller.q_home))
            hbox = QHBoxLayout()
            hbox.addWidget(btn_random)
            hbox.addSpacing(1)
            hbox.addWidget(btn_home)
            hbox.addStretch(1)
            layout.addLayout(hbox)

            hbox = QHBoxLayout()
            btn_startserver = QPushButton("Start Controller Server")
            btn_startserver.clicked.connect(self.controller.StartServer)
            hbox.addWidget(btn_startserver)
            hbox.addSpacing(1)
            btn_stopserver = QPushButton("Stop Controller Server")
            btn_stopserver.clicked.connect(self.controller.StopServer)
            hbox.addWidget(btn_stopserver)
            hbox.addStretch(1)

            layout.addSpacing(1)
            layout.addLayout(hbox)

            layout.addStretch(1)
            self.robot_control_panel = QWidget()
            self.robot_control_panel.setLayout(layout)

        if not self.robot_control_panel:
            logger.error("Robot control panel is None")
            return
        if self.robot_control_panel.isVisible():
            self.sidebar.removeTab(
                self.sidebar.indexOf(self.robot_control_panel))
            self.robot_control_panel.setVisible(False)
            self.controller.StopUpdateStateThread()
        else:
            self.sidebar.addTab(self.robot_control_panel, QIcon(
                "Resources/RobotControlPanel.png"), "RobotControl")
            self.sidebar.setCurrentWidget(self.robot_control_panel)
            self.robot_control_panel.setVisible(True)
            self.controller.StartUpdateStateThread()

    def UpdateStatusBarMsg(self, msg, level, duration=10000):
        self.status_lbl.setStyleSheet(
            "color:{}".format(self.LOGGER_COLORS[level]))
        self.status_lbl.setText("{}".format((msg)))

    def ToolBarHandle(self, a):
        logger.debug(f"tool bar was pressed {a.text()}")
        if a.text() == "RobotControl":
            self.ToggleRobotControlPanel()

    def closeEvent(self, close_event):
        if self.controller:
            logger.debug("close robot threads")
            self.controller.StopUpdateStateThread()
            self.controller.StopServer()

    def InitializeVTKRenderWindow(self):
        self.iren = QVTKRenderWindowInteractor()
        self.renderer = vtk.vtkRenderer()
        self.iren.GetRenderWindow().AddRenderer(self.renderer)
        self.ResetVTKRenderWindow()
        style = vtk.vtkInteractorStyleTrackballCamera()
        self.iren.SetInteractorStyle(style)
        self.render_node = RenderNode(self.renderer)

    def ResetVTKRenderWindow(self):
        self.renderer.RemoveAllViewProps()
        self.renderer.SetBackground(1.0, 1., 1.0)
        # Set initial camera position
        cam: vtk.vtkCamera = self.renderer.GetActiveCamera()
        cam.SetPosition(0, -5, 2)
        cam.SetFocalPoint(0, 0, 0.5)
        self.render_node = RenderNode(self.renderer)
        self.iren.Render()


class SideBar(QTabWidget):
    def __init__(self, status_signal, main_win, parent=None):
        super(SideBar, self).__init__(parent)
        self.setIconSize(QSize(20, 20))
        self.setContextMenuPolicy(Qt.CustomContextMenu)
        # Model Tree Tab
        vbox = QVBoxLayout()
        self.status_signal = status_signal
        self.main_win = main_win
        self.tree_view = QTreeWidget()
        self.tree_view.setColumnCount(1)
        self.tree_view.setContextMenuPolicy(Qt.CustomContextMenu)
        self.ctx_menu = ActorManageContextMenu(
            self.tree_view, self.main_win.render_node)
        self.tree_view.customContextMenuRequested.connect(
            self.ctx_menu.ShowContextMenu)
        self.tree_view.customContextMenuRequested.connect(
            self.UpdateModelTree)
        self.tree_view.customContextMenuRequested.connect(
            self.main_win.renderer.Render)
        self.root = QTreeWidgetItem(self.tree_view)
        self.tree_view.setHeaderLabels(["ActorName"])
        self.root.setText(0, "World")
        self.root.setIcon(0, QIcon('Resources/World.png'))
        self.tree_view.addTopLevelItem(self.root)
        vbox.addWidget(self.tree_view)
        vbox.addSpacing(2)

        self.vbox = vbox
        self.tab_model_view = QWidget()
        self.tab_model_view.setLayout(self.vbox)
        self.addTab(self.tab_model_view, QIcon(
            "Resources/ModelTree.png"), "SceneGraph")

    def UpdateModelTree(self):
        root_node: RenderNode = self.main_win.render_node

        for i in range(self.root.childCount()):
            self.root.removeChild(self.root.child(i))
        parent = self.root
        for node in root_node.children.values():
            self.AddNodeToTree(node, parent)
        self.tree_view.expandAll()

    def AddNodeToTree(self, node, parent):
        child = QTreeWidgetItem(parent)
        child.setText(0, node.name)
        if node.node_type == NodeType.Link:
            child.setIcon(0, QIcon('Resources/Link.png'))
        elif node.node_type == NodeType.Axis3d:
            child.setIcon(0, QIcon('Resources/Axis3d.png'))
        for gchild_node in node.children.values():
            self.AddNodeToTree(gchild_node, child)


def StartApp(*args, **kwargs):
    app = QApplication(*args)
    splash = QSplashScreen()
    splash.setPixmap(QPixmap('Resources/Robot.png'))
    splash.showMessage('Welcome to RobotZen',
                       Qt.AlignBottom | Qt.AlignCenter, Qt.yellow)
    splash.show()
    time.sleep(2)
    window = MainWindow()
    window.show()
    splash.finish(window)
    sys.exit(app.exec_())


if __name__ == "__main__":
    StartApp(sys.args)
