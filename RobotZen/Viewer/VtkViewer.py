#!/usr/bin/python3
"""
Copyright © 2021 Zen Shawn. All rights reserved.

@file VtkViewer.py
@author: Zen Shawn
@email: xiaozisheng2008@qq.com
@date: 10:37:26, January 31, 2021
"""

from __future__ import annotations

import os

import math
import IPython
import numpy as np
import transforms3d
import vtk
from kiwizen.common.RichLogger import RichLogger
from PyQt5.QtCore import QPoint
from PyQt5.QtGui import QGuiApplication
from PyQt5.QtWidgets import QApplication, QMainWindow
from scipy.spatial.transform import Rotation
from traitlets.config import Config
from vtk.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor
from XmlParser import RobotTree

logger = RichLogger.get_logger("VtkViewer")
IPYTHONCONFIG = Config()
IPYTHONCONFIG.InteractiveShellApp.exec_lines = [
    'import numpy as np',
    "np.set_printoptions(precision=4, suppress=True)"
]
IPYTHONCONFIG.InteractiveShellApp.gui = 'qt'
IPYTHONCONFIG.InteractiveShellApp.matplotlib = 'qt'
IPYTHONCONFIG.InteractiveShell.banner1 = "\nWelcome to RobotZen interactive shell\n"

# every QT app needs an app
app = QApplication.instance()
if not app:
    app = QApplication([])


def ComposeTo4x4Transform(xyz, euler, euler_seq="zyx", degrees=True):
    """ General form Transform

    Args:
        xyz ([type]): [description]
        euler ([type]): [description]
        euler_seq (str, optional): [description]. Defaults to "zyx".
        degrees (bool): euler angles unit is degree or rad

    Returns:
        [type]: [description]
    """
    T = np.eye(4)
    T[:3, 3] = xyz
    T[:3, :3] = Rotation.from_euler(
        euler_seq, euler, degrees=degrees).as_matrix()
    return T


def ComposeToVtkTransform(xyz, euler, euler_seq="xyz", degrees=True):
    transform = vtk.vtkTransform()
    transform.SetMatrix(ComposeTo4x4Transform(
        xyz, euler, euler_seq, degrees).ravel())
    return transform


def VtkTransformToNpArr(vtk_transform: vtk.vtkTransform):
    m: vtk.vtkMatrix4x4 = vtk_transform.GetMatrix()
    return np.array([m.GetElement(i, j) for i in range(4) for j in range(4)]).reshape(4, 4)


def VtkMatrix4x4ToNpArr(vtk_matrix4x4: vtk.vtkMatrix4x4):
    return np.array([vtk_matrix4x4.GetElement(i, j) for i in range(4) for j in range(4)]).reshape(4, 4)


def RotationMatrixToVtkOrientation(rot_matrix):
    orientation = Rotation.from_matrix(np.asarray(
        rot_matrix)).as_euler("ZXY", degrees=True)
    return orientation[[1, 2, 0]]


class Viewer(QMainWindow):
    def __init__(self):
        super(Viewer, self).__init__()
        self.setWindowTitle('RobotZen')
        size = QGuiApplication.primaryScreen().availableSize()
        self.move(QPoint(10, 10))
        self.setGeometry(0, 0, size.width() // 2, size.height() // 2)
        self.InitUI()
        self.setCentralWidget(self.iren)
        self.iren.Initialize()
        self.iren.Start()
        self.show()
        self.startTimer(100)
        app.exec_()

    def InitUI(self):
        """A simple example that uses the QVTKRenderWindowInteractor class."""
        self.iren: QVTKRenderWindowInteractor = QVTKRenderWindowInteractor()
        style = vtk.vtkInteractorStyleTrackballCamera()
        self.iren.SetInteractorStyle(style)

        self.ren = vtk.vtkRenderer()
        self.iren.GetRenderWindow().AddRenderer(self.ren)

        self.ren.SetBackground(0.8, 0.8, 0.8)

        self.iren.AddObserver("KeyPressEvent", self.keyPressEvent)
        cam = self.ren.GetActiveCamera()
        cam.SetViewUp(0, 0, 1)
        cam.SetPosition(1, 0, 0)
        cam.Azimuth(30)
        cam.Elevation(30)

        self.scene = Scene()
        self.ren.AddActor(self.scene.root_node.assem)

        self.show_text("Press e to enter interactive shell", pos=(0.0, 0.0))

    def keyPressEvent(self, iren, *args):
        if iren.GetKeySym() == "e":
            user_ns = {"scene": self.scene, 'ren': self.ren, 'iren': self.iren}
            user_ns.update(globals())
            IPython.start_ipython(user_ns=user_ns, config=IPYTHONCONFIG)
        elif iren.GetKeySym() == "q":
            app.quit()

    def timerEvent(self, evt):
        self.iren.Render()

    def show_text(self, text, pos=(0.0, 0.0)):
        colors = vtk.vtkNamedColors()
        font_size = 18
        singleLineTextProp = vtk.vtkTextProperty()
        singleLineTextProp.SetFontSize(font_size)
        singleLineTextProp.SetFontFamilyToArial()
        singleLineTextProp.BoldOff()
        singleLineTextProp.ItalicOff()
        singleLineTextProp.ShadowOff()
        textmapper = vtk.vtkTextMapper()
        textmapper.SetInput(text)
        tprop = textmapper.GetTextProperty()
        tprop.ShallowCopy(singleLineTextProp)
        tprop.SetVerticalJustificationToBottom()
        tprop.SetColor(colors.GetColor3d("Tomato"))
        textactor = vtk.vtkActor2D()
        textactor.SetMapper(textmapper)
        textactor.GetPositionCoordinate().SetCoordinateSystemToNormalizedDisplay()
        textactor.GetPositionCoordinate().SetValue(0.0, 0.0)
        self.ren.AddActor2D(textactor)


class Scene:
    def __init__(self):
        axes = ActorCreation.Axes()
        self.root_node = Node(axes, "world_axes")
        self.root_node.HideLocalAxes()
        self.nodes = {"world_axes": self.root_node}

    def GetNode(self, name):
        return self.nodes.get(name, None)

    def AddNode(self, node: Node):
        node_ = self.nodes.get(node.name, None)
        if node_ is not node:
            node_idx = 1
            name = node.name
            while node_:
                name = node.name + str(node_idx)
                node_ = self.nodes.get(name, None)
                node_idx += 1
            node.name = name
            self.nodes[name] = node
        else:
            return

        if node.parent is self.root_node:
            return
        if not node.parent:
            node.AttachTo(self.root_node)
        else:
            self.AddNode(node.parent)

    def RemoveNode(self, node: Node):
        if node.parent:
            node.parent.assem.RemovePart(node.assem)
            del self.nodes[node.name]


class Node:
    colors = vtk.vtkNamedColors()

    def __init__(self, actor, name):
        self.name = name
        self.actor: vtk.vtkActor = actor
        self.axes = ActorCreation.Axes(0.05)
        self.assem = vtk.vtkAssembly()
        self.assem.AddPart(self.actor)
        self.assem.AddPart(self.axes)
        self.parent = None
        self.children = []

    def __repr__(self):
        return f"<Node {self.name} at {id(self)}>"

    def GetChildren(self): return self.children

    def GetParent(self): return self.parent

    def SetPosition(self, pos):
        self.assem.SetPosition(*pos)

    def SetOrientation(self, intrinsic_zxy_euler):
        self.assem.SetOrientation(*intrinsic_zxy_euler)

    def SetRotationMatrix(self, rot_matrix):
        self.assem.SetOrientation(*RotationMatrixToVtkOrientation(rot_matrix))

    def SetTransform(self, transform):
        self.assem.SetOrientation(
            *RotationMatrixToVtkOrientation(transform[:3, :3]))
        self.assem.SetPosition(*transform[:3, 3])

    def GetTransform(self):
        return VtkMatrix4x4ToNpArr(self.assem.GetMatrix())

    def SetColor(self, color):
        if isinstance(color, str):
            self.actor.GetProperty().SetColor(self.colors.GetColor3d(color))
        else:
            self.actor.GetProperty().SetColor(*color)

    def SetOpacity(self, opacity):
        self.actor.GetProperty().SetOpacity(opacity)

    def SetVisibility(self, show=True):
        self.actor.SetVisibility(show)
        self.axes.SetVisibility(show)

    def ShowLocalAxes(self):
        self.axes.SetVisibility(True)

    def HideLocalAxes(self):
        self.axes.SetVisibility(False)

    def AttachTo(self, parent_node: Node, shift_to_parent_axes: bool = False):
        parent_node.children.append(self)
        if not shift_to_parent_axes:
            parent_node.assem.AddPart(self.assem)
        else:
            m_p = parent_node.assem.GetMatrix()
            m_p_inv = vtk.vtkMatrix4x4()
            vtk.vtkMatrix4x4.Invert(m_p, m_p_inv)
            m_c = self.assem.GetMatrix()
            m_c_in_p = vtk.vtkMatrix4x4()
            vtk.vtkMatrix4x4.Multiply4x4(m_p_inv, m_c, m_c_in_p)
            self.SetTransform(VtkMatrix4x4ToNpArr(m_c_in_p))
        if self.parent:
            self.parent.assem.RemovePart(self.assem)
        self.parent = parent_node


class RobotNode(Node):
    def __init__(self, urdf_path: str):
        robot_actor, link_actors, robot_tree = LoadUrdf(
            urdf_path)
        self.__link_actors = link_actors
        self.__robot_tree: RobotTree = robot_tree
        super(RobotNode, self).__init__(robot_actor, robot_tree.GetName())
        self.current_joint_states = np.asarray(robot_tree.m_home_joint_states)

    def GetRobotLinkActors(self): return self.__link_actors
    def GetRobotTree(self): return self.__robot_tree

    def GetDoF(self): return self.__robot_tree.GetDoF()

    def SetJointState(self, q: np.ndarray):
        """Set robot joint state

        Args:
            q (np.ndarray): joint degree (revolute type) or position (prismatic type)

        Returns:
            [bool]: [description]
        """
        q = np.asarray(q)
        if q.shape[0] != self.GetDoF():
            logger.error("given joint DoF is not correct!")
            return False
        for i, joint_name in enumerate(self.__robot_tree.active_joints):
            joint = self.__robot_tree.m_joints[joint_name]
            link_actor = self.__link_actors[joint['child']]
            um = link_actor.GetUserTransform()
            transform = np.eye(4)
            if joint['type'] == 'revolute':
                transform[:3, 3] = joint['origin_xyz']
                rpy = joint['origin_rpy'] + joint['axis'] * q[i]
                transform[:3, :3] = transforms3d.euler.euler2mat(
                    *np.deg2rad(rpy), axes='sxyz')
            elif joint['type'] == 'prismatic':
                transform[:3, 3] = joint['origin_xyz'] + \
                    joint['axis'] * q[i]
                transform[:3, :3] = transforms3d.euler.euler2mat(
                    *joint['origin_rpy'], axes='sxyz')
            else:
                logger.error("unspported joint type!")
                return False
            logger.info(
                f"set {joint['child']} to q[{i}]: {q[i]}; transform:\n{transform}")
            um.SetMatrix(transform.ravel())
            logger.info(
                f"{joint['child']} user transform is \n{VtkTransformToNpArr(um)}")
        self.current_joint_states = q
        return True

    def GetJointState(self):
        """Get the joint state set to robot successfully last time

        Returns:
            [type]: [description]
        """
        return self.current_joint_states

    def GetActualJointState(self):
        """Get the joint state from scene graph, maybe slower than GetJointState

        Returns:
            [type]: [description]
        """
        q = np.zeros(self.GetDoF())
        for i, joint_name in enumerate(self.__robot_tree.active_joints):
            joint = self.__robot_tree.m_joints[joint_name]
            link_actor = self.__link_actors[joint['child']]
            um = link_actor.GetUserTransform()
            um_pre = um.GetInput()
            T = VtkTransformToNpArr(um)
            if um_pre:
                T = np.linalg.inv(VtkTransformToNpArr(um_pre)) @ T
            idx = np.abs(joint['axis']).argmax()
            if joint['type'] == 'revolute':
                q[i] = (math.degrees(transforms3d.euler.mat2euler(T[:3, :3], axes='sxyz')[
                    idx]) - joint['origin_rpy'][idx]) / joint['axis'][idx]
            elif joint['type'] == 'prismatic':
                q[i] = (T[idx, 3] - joint['origin_xyz']
                        [idx]) / joint['axis'][idx]
            else:
                logger.error("unspported joint type!")
                return None
        return q


class ActorCreation:
    colors = vtk.vtkNamedColors()

    @staticmethod
    def CreateActorFromSource(src, color='grey', opacity=1.0):
        """Create a actor from data source

        Args:
            src (vtk.vtkXXXSource): [description]
            color (str, tuple): color name or normalized (r,g,b) value
            opacity (float): actor opacity, [0,1]

        Returns:
            vtk.vtkActor: vtk actor
        """
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(src.GetOutputPort())
        actor = vtk.vtkActor()
        if isinstance(color, str):
            actor.GetProperty().SetColor(__class__.colors.GetColor3d(color))
        else:
            actor.GetProperty().SetColor(*color)
        actor.GetProperty().SetOpacity(opacity)
        actor.SetMapper(mapper)
        return actor

    @staticmethod
    def Points(points: np.ndarray, color=(0.9, 0.5, 0.5), size=5, opacity=1):
        from vtk.util.numpy_support import (numpy_to_vtk,
                                            numpy_to_vtkIdTypeArray)
        points_arr = numpy_to_vtk(points, deep=True)
        points_vtk = vtk.vtkPoints()
        points_vtk.SetData(points_arr)
        cellarr = vtk.vtkCellArray()
        cells = numpy_to_vtkIdTypeArray(
            np.c_[np.arange(10), np.arange(10)], True)
        # works for vtk-9.0.1, faster because of non-copy data
        verts_arr = numpy_to_vtkIdTypeArray(
            np.arange(points.shape[0]).reshape(-1, 1), deep=True)
        offsets = numpy_to_vtk(np.arange(points.shape[0]), deep=True)
        cellarr.SetData(offsets, verts_arr)
        # for vtk 8.1.1, slower because of data copy
        # for i in range(len(points)):
        #     cellarr.InsertNextCell(1, [i])
        poly_data = vtk.vtkPolyData()
        poly_data.SetPoints(points_vtk)
        poly_data.SetVerts(cellarr)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(poly_data)
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        if isinstance(color, str):
            actor.GetProperty().SetColor(__class__.colors.GetColor3d(color))
        else:
            actor.GetProperty().SetColor(*color)
        actor.GetProperty().SetOpacity(opacity)
        actor.GetProperty().SetPointSize(size)
        return actor

    @staticmethod
    def Cone(height=0.1, radius=0.1, color=(0.5, 0.5, 0.5), opacity=1, resolution=90):
        src = vtk.vtkConeSource()
        src.SetHeight(height)
        src.SetRadius(radius)
        src.SetResolution(resolution)
        src.SetDirection(0, 1, 0)
        src.SetCenter(0, height/2, 0)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Cylinder(height=0.1, radius=0.1, color=(0.5, 0.5, 0.5), opacity=1,  resolution=90):
        src = vtk.vtkCylinderSource()
        src.SetHeight(height)
        src.SetRadius(radius)
        src.SetResolution(resolution)
        src.SetCenter(0, height/2, 0)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Axes(length=0.1):
        axes = vtk.vtkAxesActor()
        axes.AxisLabelsOff()
        axes.SetShaftTypeToCylinder()
        axes.SetTotalLength((length, length, length))
        return axes

    @staticmethod
    def Cube(xlen, ylen, zlen, color=(0.5, 0.5, 0.5), opacity=1.0):
        src = vtk.vtkCubeSource()
        src.SetXLength(xlen)
        src.SetYLength(ylen)
        src.SetZLength(zlen)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Arrow(length=0.1, color=(1.0, 0, 0), opacity=1.0):
        src = vtk.vtkArrowSource()
        src.SetShaftRadius(length*0.01)
        src.SetTipRadius(length*0.01)
        src.SetTipLength(0.2)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Line(point1, point2, color=(0.5, 0.6, 0.9), opacity=1.0):
        src = vtk.vtkLineSource()
        src.SetPoint1(*point1)
        src.SetPoint2(*point2)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def PolyLine(points, color=(0.4, 0.6, 0.9), opacity=1.0):
        """Create a polyline actor

        Args:
            points ([type]): vtk.vtkPoints or (N, 3) array
            color (tuple, optional): color name or normalized (r, g, b) value. Defaults to (0.4, 0.6, 0.9).
            opacity (float, optional): [description]. Defaults to 1.0.

        Returns:
            [type]: [description]
        """
        src = vtk.vtkPolyLineSource()
        src.SetNumberOfPoints(len(points))
        if isinstance(points, vtk.vtkPoints):
            src.SetPoints(points)
        else:
            for i in range(len(points)):
                src.SetPoint(i, *points[i])
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Sphere(radius, start_phi=0, start_theta=0, color=(0.4, 0.6, 0.9), opacity=1.0, resolution=90):
        """Create a sphere actor

        Args:
            radius (float): sphere radius
            start_phi (float): [0, 360], start angle between z-axis
            start_theta (float): [0, 360], start angle between x-axis
            color (tuple, optional): color name or normalized (r, g, b) value. Defaults to (0.4, 0.6, 0.9).
            opacity (float, optional): [description]. Defaults to 1.0.

        Returns:
            [type]: [description]
        """
        src = vtk.vtkSphereSource()
        src.SetPhiResolution(resolution)
        src.SetThetaResolution(resolution)
        src.SetStartPhi(start_phi)
        src.SetStartTheta(start_theta)
        src.SetRadius(radius)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Plane(origin, point1, point2, color=(0.4, 0.6, 0.0), opacity=1.0):
        """[summary]

        Args:
            origin ([type]): plane left-bottom corner
            point1 ([type]): any point on the plane
            point2 ([type]): any other point on the plane
            color (tuple, optional): [description]. Defaults to (0.4, 0.6, 0.0).
            opacity (float, optional): [description]. Defaults to 1.0.

        Returns:
            [type]: [description]
        """
        src = vtk.vtkPlaneSource()
        src.SetOrigin(*origin)
        src.SetPoint1(*point1)
        src.SetPoint2(*point2)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Arc(origin, point1, point2, color=(0.4, 0.6, 0.0), opacity=1.0, resolution=90):
        """[summary]

        Args:
            origin ([type]): arc center
            point1 ([type]): start point of arc
            point2 ([type]): end point of arc
            color (tuple, optional): [description]. Defaults to (0.4, 0.6, 0.0).
            opacity (float, optional): [description]. Defaults to 1.0.

        Returns:
            [type]: [description]
        """
        src = vtk.vtkArcSource()
        src.SetOrigin(*origin)
        src.SetPoint1(*point1)
        src.SetPoint2(*point2)
        src.SetResolution(90)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Sector(inner_radius=0.05, out_radius=0.1, start_angle=0, end_angle=90, z=0, resolution=90, color=(0.4, 0.6, 0.0), opacity=1.0):
        src = vtk.vtkSectorSource()
        src.SetInnerRadius(inner_radius)
        src.SetOuterRadius(out_radius)
        src.SetStartAngle(start_angle)
        src.SetEndAngle(end_angle)
        src.SetCircumferentialResolution(resolution)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Disk(inner_radius=0.05, out_radius=0.1, z=0, resolution=90, color=(0.4, 0.6, 0.0), opacity=1.0):
        src = vtk.vtkDiskSource()
        src.SetInnerRadius(inner_radius)
        src.SetOuterRadius(out_radius)
        src.SetCircumferentialResolution(resolution)
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def RegularPolygon(num_sides=5, radius=0.5, use_polyline=False, color=(0.4, 0.6, 0.0), opacity=1.0, resolution=90):
        src = vtk.vtkRegularPolygonSource()
        src.SetRadius(radius)
        src.SetNumberOfSides(num_sides)
        if use_polyline:
            src.GeneratePolygonOff()
        return __class__.CreateActorFromSource(src, color, opacity)

    @staticmethod
    def Mesh(fpath: str, color=(0.4, 0.6, 0.0), opacity=1.0):
        if fpath.endswith(".stl") or fpath.endswith(".STL"):
            reader = vtk.vtkSTLReader()
        elif fpath.endswith(".obj"):
            reader = vtk.vtkOBJReader()
        elif fpath.endswith(".ply"):
            reader = vtk.vtkPLYReader()
        else:
            logger.error(f"unsupported file format: {fpath}")
            return None

        reader.SetFileName(fpath)
        return __class__.CreateActorFromSource(reader, color, opacity)


def LoadUrdf(fpath):
    robot_tree = RobotTree(fpath)
    joints = robot_tree.GetJoints()
    links = robot_tree.GetLinks()
    pos = np.zeros(3)
    rot = np.zeros(3)
    robot_actor = vtk.vtkAssembly()
    link_actors = {}
    transform1 = None
    for node in robot_tree.GetChain():
        link = links.get(node, False)
        if not link or link.get("visual_mesh", "") == "":
            continue
        link_mesh_file: str = link.get("visual_mesh", "")
        rgba = link.get("color", (0.5, 0.5, 0.5, 1.0))
        link_actor = ActorCreation.Mesh(
            link_mesh_file, color=rgba[:3], opacity=rgba[3])
        if not link_actor:
            logger.error(
                f"link mesh file {link_mesh_file} is not loaded successfully!")
            return None, None, None

        link_actors[link['name']] = link_actor
        if link["parent"]:
            parent_joint_rpy = joints[link["parent"]]["origin_rpy"]
            parent_joint_pos = joints[link["parent"]]["origin_xyz"]
            transform2 = ComposeToVtkTransform(
                parent_joint_pos, parent_joint_rpy, euler_seq='xyz', degrees=True)
            transform2.SetInput(transform1)
            link_actor.SetUserTransform(transform2)
            transform1 = transform2
        robot_actor.AddPart(link_actor)
    return robot_actor, link_actors, robot_tree


if __name__ == '__main__':
    urdf_path = os.getenv('HOME') + \
        "/Rvbust/Sources/RobotZen/Models/GP12/GP12.urdf"
    viewer = Viewer()
