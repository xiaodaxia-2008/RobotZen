#!/usr/bin/python3
# Written by Zen Shawn

import pickle
import select
import socket
import time
from threading import Thread
from typing import Dict, List, Union

import numpy as np
import vtk
from PyQt5.QtCore import QObject
from PyQt5.QtCore import pyqtSignal as Signal

from ..Common import RobotTree, ZenLogger
from ..MRKine import FKinSpace, IKinSpace
from ..Trajectory import ComputeTrajectory
from ..SceneGraph.RobotModel import RobotModel

logger = ZenLogger.get_logger(__name__, ZenLogger.INFO)


class Controller(QObject):
    singal_robot_state_change = Signal()

    def __init__(self, robot_model: RobotModel, **kwargs):
        super(Controller, self).__init__()
        self.robot_model = robot_model
        self.motion_server = None
        self.robot_actors = robot_model.actors
        self.robot_tree = robot_model.robot_tree
        self.dof = self.robot_tree.GetDoF()
        self.interp_period = 0.050
        self.q_home = np.zeros(self.dof)
        self.q_cur = [0.0 for _ in range(self.dof)]
        self.link_init_poses = {}
        self.update_state_thread = False
        joints = self.robot_tree.m_joints
        jls_lu = np.ones((self.robot_tree.GetDoF(), 2))
        jls = np.ones((3, self.robot_tree.GetDoF()))  # vel, acc, jerk
        for i, joint_name in enumerate(self.robot_tree.active_joints):
            jls[0, i] = joints[joint_name]['limit'].get('velocity', 1.0)
            jls[1, i] = joints[joint_name]['limit'].get('acceleration', 1.0)
            jls[2, i] = joints[joint_name]['limit'].get('jerk', 1.0)
            jls_lu[i, 0] = joints[joint_name]['limit'].get('lower', -1.57)
            jls_lu[i, 1] = joints[joint_name]['limit'].get('upper', 1.57)
        self.joint_limits = jls
        self.vlim = np.c_[-self.joint_limits[0], self.joint_limits[0]].T
        self.vlim = np.rad2deg(self.vlim)
        self.alim = np.c_[-self.joint_limits[1], self.joint_limits[1]].T
        self.alim = np.rad2deg(self.alim)
        self.joint_position_limits = jls_lu
        self.target_joint = [0.0 for _ in range(self.dof)]
        self.target_joint_updated = False

        self.traj_start_time = time.time()
        self.traj = None

        self.server = None

    def GetDoF(self):
        return self.robot_tree.GetDoF()

    def GetJointPosition(self) -> Union[List[float], np.ndarray]:
        """Get current robot joint position

        Returns:
            Union[List[float], np.ndarray]: current robot joint position, unit degree TODO, use rad instead
        """
        return self.q_cur

    def GetPose(self) -> np.ndarray:
        """Get current robot tcp pose

        Returns:
            [np.ndarray]: 4x4 transform matrix
        """
        return self.FK(self.q_cur)

    def StartServer(self):
        """Start a UDP server to access remote control command, current support:
        - {"MoveJ": [0,0,0,0,0,0,0]}
        - {"ServoJ": [0,0,0,0,0,0,0]}
        """
        # A UDP server
        if self.server is None:
            self.server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.server.bind(("0.0.0.0", 52416))
            self.server.setblocking(False)
            # self.thrd = Thread(target=self._Update, daemon=False)
            # self.thrd.start()

    def StopServer(self):
        """Stop UDP server for remote control
        """
        logger.debug(f"StopServer...")
        if self.server is not None:
            self.server.close()
            self.server = None

    def RandomState(self, wait=False):
        """Move robot to a random state

        Args:
            wait (bool, optional): if false, non-blocking. Defaults to False.

        Returns:
            [type]: [description]
        """
        joints = np.random.uniform(
            self.joint_position_limits[:, 0], self.joint_position_limits[:, 1], self.robot_tree.GetDoF())
        return self.MoveJ(np.rad2deg(joints), wait)

    def FK(self, joints: List[float]) -> np.ndarray:
        """Compute robot forward kinematics

        Args:
            joints ([type]): robot joint position, unit in degree

        Returns:
            [np.ndarray]: robot cartesian pose, 4x4 np.array matrix
        """
        pose: np.ndarray = FKinSpace(self.robot_tree.m_home_pose,
                                     self.robot_tree.m_s_list, np.deg2rad(joints))
        return pose

    def IK(self, pose: np.ndarray) -> Union[List[float], None]:
        """Compute robot inverse kinematics

        Args:
            pose (np.ndarray): 4x4 transform matrix

        Returns:
            List[float]: robot joint position if there is a solution else Nonne
        """
        joint_position, ret = IKinSpace(self.robot_tree.m_s_list, self.robot_tree.m_home_pose,
                                        pose, np.deg2rad(self.GetJointPosition()), 0.01, 0.001)
        return np.rad2deg(joint_position) if ret else None

    def MoveJ(self, joints, wait=False):
        """Move robot joints

        Arguments:
            joints {list, np.array} -- target joints, dimension: dof

        Returns:
            bool -- result
        """
        traj = ComputeTrajectory(
            np.array([self.GetJointPosition(), joints]), self.vlim, self.alim)
        return self.FollowTraj(traj, wait)

    def FollowTraj(self, traj, wait=False):
        """Follow a toppra trajecotry

        Arguments:
            traj {class} -- joint trajectory, should have property "duration" and "eval" method
            wait (bool, optional): blocking or new thread. Defaults to False.

        Returns:
            bool -- result
        """
        if not wait:
            thread = Thread(target=self.FollowTraj, args=(
                traj,), kwargs={"wait": True}, daemon=False)
            thread.start()
            return True
        t0 = time.time()
        t = 0
        while t < traj.duration:
            self._ServoJ(traj.eval(t))
            t = time.time() - t0
            time.sleep(self.interp_period)
        return True

    def __del__(self):
        logger.info("Deleting controller")
        self.StopUpdateStateThread()
        self.StopServer()

    def _ServoJ(self, q):
        logger.debug(f"Servo to: {q}")
        self.target_joint = q
        self.target_joint_updated = True

    def _Sync(self):
        if not self.target_joint_updated:
            return
        logger.debug(f"sync to : {self.target_joint}")
        self.robot_model.SetJointPosition(self.target_joint)
        self.q_cur = self.target_joint.copy()
        self.singal_robot_state_change.emit()
        self.target_joint_updated = False

    def StartUpdateStateThread(self):
        self.update_state_thread = True
        Thread(target=self._Update, daemon=False).start()

    def StopUpdateStateThread(self):
        self.update_state_thread = False

    def _Update(self):
        logger.info("Start updating robot state")
        while self.update_state_thread:
            self._ProcessRequst()
            self._Sync()
            time.sleep(0.01)
        logger.info("Stop updating robot state")

    def _ProcessRequst(self):
        """Process remote control request
        """
        logger.debug(f"Waiting client request...")
        if self.server is None:
            return
        server = self.server
        try:
            data, addr = server.recvfrom(1024)
        except BlockingIOError:
            logger.debug("There is no data")
            return
        request = pickle.loads(data)
        msg_type = request.get("MsgType", "")
        logger.info(f"Received request: {request}")
        if msg_type == "MoveJ":
            q = request.get("Target", [])
            if len(q) == self.dof:
                self.MoveJ(q)
                server.sendto(b"OK", 0, addr)
                return
            else:
                server.sendto(
                    f"DoF({len(q)}) of requested data != DoF({self.dof}) of controller".encode(), 0, addr)
        elif msg_type == "ServoJ":
            q = request.get("Target", [])
            if len(q) == self.dof:
                self._ServoJ(q)
                server.sendto(b"OK", 0, addr)
                return
            else:
                server.sendto(
                    f"DoF({len(q)}) of requested data != DoF({self.dof}) of controller".encode(), 0, addr)
        elif msg_type == "GetPosition":
            q = self.GetJointPosition()
            data = {"JointPosition": list(q)}
            server.sendto(pickle.dumps(data), 0, addr)
        else:
            server.sendto(
                f"Unknown message type {msg_type}".encode("utf8"), 0, addr)

    def _FollowTraj(self):
        if self.traj is not None:
            t = time.time() - self.traj_start_time
            if t >= self.traj.duration:
                self._ServoJ(self.traj.eval(self.traj.duration))
                self.traj = None
            else:
                self._ServoJ(self.traj.eval(t))


if __name__ == "__main__":
    urdf_path = "/home/xiaodaxia/Rvbust/Sources/RobotZenVispy/Models/GP12/GP12.urdf"
    robot_tree = RobotTree(urdf_path)
    controller = Controller(None, robot_tree)
    controller.StartServer()
    from IPython import embed
    embed()
