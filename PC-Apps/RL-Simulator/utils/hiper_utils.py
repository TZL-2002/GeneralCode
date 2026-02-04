import numpy as np
from scipy.spatial.transform import Rotation as Rot

def _sanitize_angle(angle, degrees):
    ang = np.asarray(angle, dtype=float)
    if np.any(np.isnan(ang)) or np.any(np.isinf(ang)):
        raise ValueError(f"Error: Angle contains NaN / Inf: {ang}")
    if degrees:
        ang = np.deg2rad(ang)
    return ang

def rot_x(angle, degrees=False):   # roll
    a = _sanitize_angle(angle, degrees)
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0],
                     [0, c, -s],
                     [0, s,  c]])

def rot_y(angle, degrees=False):   # pitch
    a = _sanitize_angle(angle, degrees)
    c, s = np.cos(a), np.sin(a)
    return np.array([[ c, 0,  s],
                     [ 0, 1,  0],
                     [-s, 0,  c]])

def rot_z(angle, degrees=False):   # yaw
    a = _sanitize_angle(angle, degrees)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0],
                     [s,  c, 0],
                     [0,  0, 1]])

def ypr_to_R(ypr, degrees=False):
    yaw, pitch, roll = ypr
    return rot_z(yaw, degrees) @ rot_y(pitch, degrees) @ rot_x(roll, degrees)



def R_to_quat(R):
    '''
    Converts a rotation matrix in SO(3) to a quaternion in xyzw format.
    '''
    rotation = Rot.from_matrix(R)
    return rotation.as_quat()

def ypr_to_quat(ypr, degrees=False):
    '''
    Converts yaw, pitch, roll angles to a quaternion in xyzw format.

    Args:
        ypr: (numpy.ndarray) 3-element array with yaw, pitch, roll
        degrees: (bool) flag to use if the angles are in degrees,
            default=False
    Returns:
        quaternion: (numpy.ndarray) 4-element array with quaternion components [x, y, z, w]
    '''

    if degrees:
        ypr = np.deg2rad(ypr)
    # First, get the rotation matrix using the existing ypr_to_R function
    R_matrix = ypr_to_R(ypr)

    # Create a rotation object from the rotation matrix
    rotation = Rot.from_matrix(R_matrix)

    # Get the quaternion in [x, y, z, w] format
    quaternion = rotation.as_quat()

    return quaternion

def rpy_to_quat(rpy, degrees=False):
    '''
    Converts roll, pitch, yaw angles to a quaternion in xyzw format.
    '''
    return ypr_to_quat(rpy[::-1], degrees)