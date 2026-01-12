#!/usr/bin/python3
# Written by Zen Shawn
import os
from threading import Thread

import numpy as np
import vtk
from path import Path
from scipy.spatial.transform import Rotation
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

from ..Common import RobotTree, ZenLogger
from .SceneGraph import BaseNode, RenderNode, NodeType

ZenLogger(console_log_level=ZenLogger.DEBUG)
logger = ZenLogger.get_logger(__name__)


def LoadPlyMesh(mesh_file: str, renderer=None):
    reader = vtk.vtkPLYReader()
    reader.SetFileName(mesh_file)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(reader.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    if renderer:
        renderer.AddActor(actor)
    return actor


def LoadObjMesh(mesh_file: str, renderer=None):
    reader = vtk.vtkOBJReader()
    reader.SetFileName(mesh_file)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(reader.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    if renderer:
        renderer.AddActor(actor)
    return actor


def LoadStlMesh(mesh_file: str, renderer=None):
    reader = vtk.vtkSTLReader()
    reader.SetFileName(mesh_file)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(reader.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    if renderer:
        renderer.AddActor(actor)
    return actor


def LoadDaeMesh(mesh_file: str, renderer=None):
    import trimesh
    dae_data = trimesh.exchange.dae.load_collada(mesh_file)
    geo = dae_data.get('geometry')
    asm_actor = vtk.vtkAssembly()
    rgba = [0.7, 0.7, 0.7, 1.0]
    if geo:
        for _, mesh_data in geo.items():
            fpath = Path(os.getenv('HOME')) / ".Temp"
            os.makedirs(fpath, exist_ok=True)
            trimesh.exchange.export.export_mesh(
                trimesh.Trimesh(**mesh_data), fpath / "temp.stl")
            reader = vtk.vtkSTLReader()
            reader.SetFileName(fpath / "temp.stl")
            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputConnection(reader.GetOutputPort())
            mapper.Update()
            actor = vtk.vtkActor()
            actor.SetMapper(mapper)
            asm_actor.AddPart(actor)
    if renderer:
        renderer.AddActor(asm_actor)
    return asm_actor


def LoadMesh(mesh_file: str, parent=None):
    actor = None
    if Path(mesh_file).suffix.lower().endswith(".stl"):
        actor = LoadStlMesh(mesh_file)
    elif Path(mesh_file).suffix.lower().endswith(".obj"):
        actor = LoadObjMesh(mesh_file)
    elif Path(mesh_file).suffix.lower().endswith(".dae"):
        actor = LoadDaeMesh(mesh_file)
    elif Path(mesh_file).suffix.lower().endswith(".ply"):
        actor = LoadPlyMesh(mesh_file)
    return actor


def LoadUrdf(urdf_path: str):
    robot_tree = RobotTree(urdf_path)
    joints = robot_tree.GetJoints()
    links = robot_tree.GetLinks()
    actors = {}
    axes_actors = []
    transform1 = None
    for node in robot_tree.GetChain():
        link = links.get(node, False)
        if not link or link.get("visual_mesh", "") == "":
            continue
        f: str = link.get("visual_mesh", "")
        actor = LoadMesh(f)
        if not actor:
            return None, None
        try:
            rgba = link.get("color", (0.5, 0.5, 0.5, 1.0))
            prop = actor.GetProperty()
            prop.SetColor(*rgba[:3])
            prop.SetOpacity(rgba[3])
        except Exception:
            parts: vtk.vtkProp3DCollection = actor.GetParts()
            num = parts.GetNumberOfItems()
            for i in range(num):
                rgba = link.get("color", (0.5, 0.1, 0.8, 1.0))
                prop = parts.GetItemAsObject(i).GetProperty()
                prop.SetColor(*rgba[:3])
                prop.SetOpacity(rgba[3])
        render.AddActor(actor)
        actors[link['name']] = actor
        logger.info(f"link: {link['name']}")
        if link["parent"]:
            parent_joint_pos = joints[link["parent"]]["origin_xyz"]
            parent_joint_rpy = joints[link["parent"]]["origin_rpy"]
            transform2 = vtk.vtkTransform()
            transform2.Translate(parent_joint_pos)
            # TODO: check the follow code, rpy sequence
            transform2.RotateZ(parent_joint_rpy[2])
            transform2.RotateX(parent_joint_rpy[1])
            transform2.RotateY(parent_joint_rpy[0])
            transform2.SetInput(transform1)
            actor.SetUserTransform(transform2)
            transform1 = transform2

            axes = vtk.vtkAxesActor()
            axes.AxisLabelsOff()
            axes.DragableOff()
            axes.SetShaftTypeToCylinder()
            axes.SetTotalLength((0.2, 0.2, 0.2))
            axes.SetUserTransform(transform2)
            render.AddActor(axes)
            axes_actors.append(axes)
    return actors, robot_tree


class RobotModel:
    def __init__(self, urdf_path: str):
        self.__urdf = urdf_path
        self.__actors = {}
        self.link_init_poses = {}
        self.robot_tree = None
        self.LoadUrdf(self.__urdf)

    def GetLinkActor(self, link_name):
        return self.actors.get(link_name, None)

    def SetJointPosition(self, q: np.ndarray):
        for i, (axis, link_name) in enumerate(zip(self.robot_tree.active_joints_axis, self.robot_tree.active_links)):
            actor = self.GetLinkActor(link_name)
            if actor:
                transform: vtk.vtkTransform = actor.GetUserTransform()
                transform.SetMatrix(
                    self.link_init_poses[link_name].GetMatrix())
                transform.RotateWXYZ(q[i], *axis)

    @property
    def actors(self): return self.__actors

    def LoadUrdf(self, urdf_path: str):
        robot_tree = RobotTree(urdf_path)
        joints = robot_tree.GetJoints()
        links = robot_tree.GetLinks()
        parent_node = None
        for node in robot_tree.GetChain():
            link = links.get(node, False)
            if not link or link.get("visual_mesh", "") == "":
                continue
            f: str = link.get("visual_mesh", "")
            actor = LoadMesh(f)
            if not actor:
                return False
            self.__actors[link['name']] = actor
            try:
                rgba = link.get("color", (0.5, 0.5, 0.5, 1.0))
                prop = actor.GetProperty()
                prop.SetColor(*rgba[:3])
                prop.SetOpacity(rgba[3])
            except Exception:
                parts: vtk.vtkProp3DCollection = actor.GetParts()
                num = parts.GetNumberOfItems()
                for i in range(num):
                    rgba = link.get("color", (0.5, 0.1, 0.8, 1.0))
                    prop = parts.GetItemAsObject(i).GetProperty()
                    prop.SetColor(*rgba[:3])
                    prop.SetOpacity(rgba[3])
            logger.info(f"link: {link['name']}")
            if link["parent"]:
                parent_joint_pos = joints[link["parent"]]["origin_xyz"]
                parent_joint_rpy = joints[link["parent"]]["origin_rpy"]
                transform2 = vtk.vtkTransform()
                transform2.Translate(parent_joint_pos)
                # TODO: check the follow code, rpy sequence
                transform2.RotateZ(parent_joint_rpy[2])
                transform2.RotateX(parent_joint_rpy[1])
                transform2.RotateY(parent_joint_rpy[0])
                self.link_init_poses[link['name']] = vtk.vtkTransform()
                self.link_init_poses[link['name']].DeepCopy(transform2)
                actor.SetUserTransform(transform2)
                node_link = BaseNode(link['name'], actor, parent_node, NodeType.Link)

                axes = vtk.vtkAxesActor()
                axes.AxisLabelsOff()
                axes.DragableOff()
                axes.SetShaftTypeToCylinder()
                axes.SetTotalLength((0.2, 0.2, 0.2))
                _ = BaseNode(f'{node}_axes', axes, node_link, NodeType.Axis3d)
                parent_node = node_link
            else:
                self.root_node = BaseNode(link['name'], actor)
                parent_node = self.root_node
        self.robot_tree = robot_tree
