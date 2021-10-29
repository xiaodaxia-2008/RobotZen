#!/usr/bin/python3
# Written by Zen Shawn

from __future__ import annotations

from typing import Dict, List
from enum import Enum

import numpy as np
import vtk

from ..Common import *

logger = ZenLogger.get_logger(__name__)


class NodeType(Enum):
    Renderer = 0
    Link = 1
    Axis3d = 2


class BaseNode:
    def __init__(self,  name: str, actor: vtk.vtkActor, parent: BaseNode = None, node_type: NodeType = NodeType.Link):
        self.name = name
        self.__id = hash(self)
        # hierarchy tree
        self.__children: Dict[int, BaseNode] = {}
        self.__parent = None
        self.__actor = actor
        if not actor.GetUserTransform():
            self.__actor.SetUserTransform(vtk.vtkTransform())
        # this is the root node
        self.__render_node: RenderNode = None
        self.node_type = node_type

        self.AttachTo(parent)

    def __repr__(self):
        return f"<BaseNode {self.name} at {id(self):0x}>"

    @property
    def id(self): return self.__id

    @property
    def actor(self) -> vtk.vtkActor: return self.__actor

    @property
    def children(self): return self.__children

    @property
    def parent(self) -> BaseNode: return self.__parent

    def GetChild(self, child_id):
        return self.children.get(child_id, None)

    def SetColor(self, rgba: List[float]):
        prop: vtk.vtkProperty = self.actor.GetProperty()
        prop.SetColor(*rgba[:3])
        prop.SetOpacity(rgba[3])
        prop.GetColor()

    def GetColor(self) -> List[float]:
        prop: vtk.vtkProperty = self.actor.GetProperty()
        color = prop.GetColor()
        opacity = prop.GetOpacity()
        return (*color, opacity)

    def SetVisible(self, visible: bool):
        self.actor.SetVisibility(visible)

    def SetTransform(self, transform: np.ndarray):
        m = vtk.vtkMatrix4x4()
        m.DeepCopy(transform.ravel())
        vtk_trans: vtk.vtkTransform = self.actor.GetUserTransform()
        vtk_trans.SetMatrix(m)

    def AttachTo(self, parent_node: BaseNode):
        """Attach to a node, if attach to None, the node and its sub nodes will be deleted from scene graph

        Args:
            parent_node (BaseNode): [description]
        """
        if parent_node is self:
            return
        if parent_node:
            ut: vtk.vtkTransform = self.actor.GetUserTransform()
            ut.SetInput(parent_node.actor.GetUserTransform())
            # add node to scene graph and show
            if not self.IsInSceneGraph() and parent_node.IsInSceneGraph():
                renderer = parent_node.renderer
                renderer.AddActor(self.actor)
            if self.IsInSceneGraph() and not parent_node.IsInSceneGraph():
                renderer = self.renderer
                renderer.RemoveActor(self.actor)
            self.__render_node = parent_node.render_node
            self.__parent = parent_node
            parent_node.__children[self.id] = self
        else:
            if self.IsInSceneGraph():
                renderer = self.renderer
                # node has no children
                renderer.RemoveActor(self.actor)
            self.__render_node = None
            self.__parent = None
            ut: vtk.vtkTransform = self.actor.GetUserTransform()
            ut.SetInput(None)
        for child_node in self.children.values():
            child_node.AttachTo(self)

    def IsChildOf(self, node: BaseNode) -> bool:
        if self.id in node.children:
            return True
        for child in node.children:
            return self.IsChildOf(child)

    def IsInSceneGraph(self) -> bool:
        """Is the current node is one of whole scene graph. If true, its actor has been loaded.

        Returns:
            bool: [description]
        """
        return self.render_node is not None

    def GetTree(self):
        if not self.children:
            return None
        tree = {}
        for child in self.children.values():
            tree[child.name] = child.GetTree()
        return tree

    @property
    def render_node(self): return self.__render_node

    @property
    def renderer(
        self): return self.render_node.renderer if self.render_node else None

    def GetNode(self, name):
        for child in self.children.values():
            if child.name == name:
                return child
        for child in self.children.values():
            node = child.GetNode(name)
            if node:
                return node
        return None


class RenderNode(BaseNode):
    def __init__(self, renderer):
        world_axes = vtk.vtkAxesActor()
        world_axes.AxisLabelsOff()
        world_axes.SetShaftTypeToCylinder()
        world_axes.SetTotalLength((0.3, 0.3, 0.3))
        self.__renderer = renderer
        self.__render_node = self
        self.renderer.AddActor(world_axes)
        super(__class__, self).__init__(
            "World", world_axes, self, NodeType.Renderer)

    def __repr__(self):
        return f"<RenderNode {self.name} at {id(self):0x}>"

    @property
    def renderer(self) -> vtk.vtkRenderer: return self.__renderer

    @property
    def render_node(self) -> vtk.vtkRenderer: return self.__render_node
