#!/usr/bin/python3
"""
Copyright © 2021 Zen Shawn. All rights reserved.

@file ActorContext.py
@author: Zen Shawn
@email: xiaozisheng2008@qq.com
@date: 20:33:59, January 10, 2021
"""

from kiwizen.common.RichLogger import RichLogger
from PyQt5 import Qt
from PyQt5.QtGui import QCursor
from PyQt5.Qt import QMenu
from PyQt5.QtWidgets import QTreeWidget
from ..SceneGraph.SceneGraph import RenderNode, BaseNode
logger = RichLogger.get_logger(__name__)


class ActorManageContextMenu:
    def __init__(self, parent: QTreeWidget, render_node: RenderNode):
        self.parent: QTreeWidget = parent
        self.render_node = render_node
        self.CreateContextMenu(parent)

    def CreateContextMenu(self, parent):
        '''
        创建右键菜单
        '''
        self.contextMenu = QMenu(parent)
        self.action_delete = self.contextMenu.addAction(u'delete')
        self.action_hide = self.contextMenu.addAction(u'hide')
        self.action_delete.triggered.connect(self.DeleteActor)
        self.action_hide.triggered.connect(self.HideActor)

    def ShowContextMenu(self, *args, **kwargs):
        logger.info(f"show context menu {args}, {kwargs}")
        self.contextMenu.exec_(QCursor.pos())

    def DeleteActor(self):
        for item in self.parent.selectedItems():
            logger.info(f"delete {item.text(0)}")
            node: BaseNode = self.render_node.GetNode(item.text(0))
            logger.info(f"delete {node}")
            node.AttachTo(None)

    def HideActor(self):
        for item in self.parent.selectedItems():
            logger.info(f"hide {item.text(0)}")
            node: BaseNode = self.render_node.GetNode(item.text(0))
            logger.info(f"hide {node}")
            node.actor.SetVisibility(False)
