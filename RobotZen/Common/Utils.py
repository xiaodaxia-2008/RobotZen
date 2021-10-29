#!/usr/bin/python3

from typing import List, Union

import numpy as np
import vtk
from scipy.spatial.transform import Rotation

JointType = Union[List[float], np.ndarray]


def ToTransformNormForm(xyz, euler, euler_seq="zyx"):
    """ General form Transform, note 'xyz' is at T[3, :3]

    Args:
        xyz ([type]): [description]
        euler ([type]): [description]
        euler_seq (str, optional): [description]. Defaults to "zyx".

    Returns:
        [type]: [description]
    """
    T = np.eye(4)
    T[:3, 3] = xyz
    T[:3, :3] = Rotation.from_euler(euler_seq, euler).as_matrix()
    return T


def TransformToXYZRPY(T: np.ndarray) -> Union[List[float], np.ndarray]:
    xyzrpy = np.zeros(6)
    xyzrpy[:3] = T[:3, 3]
    xyzrpy[3:] = Rotation.from_matrix(T[:3, :3]).as_euler("zyx")
    return xyzrpy


def XYZRPYToTransform(xyzrpy: JointType) -> np.ndarray:
    return ToTransformNormForm(xyzrpy[:3], xyzrpy[3:], 'zyx')


def VtkTransformToNpArr(vtk_transform: vtk.vtkTransform):
    m: vtk.vtkMatrix4x4 = vtk_transform.GetMatrix()
    return np.array([m.GetElement(i, j) for i in range(4) for j in range(4)]).reshape(4, 4)


def VtkMatrix4x4ToNpArr(vtk_matrix4x4: vtk.vtkMatrix4x4):
    return np.array([vtk_matrix4x4.GetElement(i, j) for i in range(4) for j in range(4)]).reshape(4, 4)


def RotationMatrixToVtkOrientation(rot_matrix):
    orientation = Rotation.from_matrix(np.asarray(rot_matrix)).as_euler("ZXY", degrees=True)
    return orientation[[1, 2, 0]]
