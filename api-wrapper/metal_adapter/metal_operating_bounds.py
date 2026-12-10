"""Left jaw-tip operating bounds and URDF forward kinematics, in millimetres."""

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def _rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c+x*x*(1-c), x*y*(1-c)-z*s, x*z*(1-c)+y*s],
                     [y*x*(1-c)+z*s, c+y*y*(1-c), y*z*(1-c)-x*s],
                     [z*x*(1-c)-y*s, z*y*(1-c)+x*s, c+z*z*(1-c)]])


def _origin_transform(origin):
    xyz = [float(v) for v in origin.attrib.get('xyz', '0 0 0').split()]
    roll, pitch, yaw = [float(v) for v in origin.attrib.get('rpy', '0 0 0').split()]
    transform = np.eye(4)
    transform[:3, :3] = (_rotation([0, 0, 1], yaw) @
                         _rotation([0, 1, 0], pitch) @
                         _rotation([1, 0, 0], roll))
    transform[:3, 3] = xyz
    return transform


class LeftJawOperatingBounds:
    def __init__(self, frame_path, urdf_path):
        frame = json.loads(Path(frame_path).read_text())
        if frame.get('frame') != 'camera_wood':
            raise ValueError('Expected camera_wood frame')
        self.arm = frame.get('arm', 'left')
        if self.arm not in ('left','right'):
            raise ValueError('Unknown arm in frame')
        self.model_offsets_rad = np.deg2rad(frame.get('joint_model_offsets_deg', [0]*6))
        if self.model_offsets_rad.shape != (6,) or not np.isfinite(self.model_offsets_rad).all():
            raise ValueError('Invalid joint model offsets')
        self.wood_t_base = np.asarray(frame[f'wood_T_{self.arm}_base'], dtype=float)
        self.tip_link6 = np.asarray(frame[f'{self.arm}_link6_T_jaw_midpoint_translation_m'] + [1.0])
        if (self.wood_t_base.shape != (4, 4) or self.tip_link6.shape != (4,) or
                not np.isfinite(self.wood_t_base).all() or
                not np.isfinite(self.tip_link6).all()):
            raise ValueError('Invalid frame transform')
        # A fitted virtual base must not shift the physical workspace limits.
        datum = np.asarray(frame.get(f'physical_datum_wood_T_{self.arm}_base',
                                     self.wood_t_base), dtype=float)
        if datum.shape != (4, 4) or not np.isfinite(datum).all():
            raise ValueError('Invalid physical workspace datum')
        j1 = datum[:3, 3] * 1000
        self.j1_xy_mm = [float(j1[0]), float(j1[1])]
        self.max_xy_radius_mm = 550.0
        self.minimum_mm = [float(j1[0]-550), float(j1[1]-100), 0.0]
        self.maximum_mm = [float(j1[0]+550), float(j1[1]+660), 1000.0]
        root = ET.parse(urdf_path).getroot()
        self.joints = []
        for index in range(1, 7):
            joint = root.find(f"joint[@name='JOINT{index}']")
            if joint is None:
                joint = root.find(f"joint[@name='joint{index}']")
            if joint is None:
                raise ValueError(f'Joint {index} absent from URDF')
            origin = _origin_transform(joint.find('origin'))
            axis = [float(v) for v in joint.find('axis').attrib['xyz'].split()]
            self.joints.append((origin, axis))

    def jaw_tip_wood_mm(self, joints_rad):
        transform = self.link6_transform_wood(joints_rad)
        return (transform @ self.tip_link6)[:3] * 1000

    def link6_transform_wood(self, joints_rad):
        if len(joints_rad) != 6 or not all(math.isfinite(v) for v in joints_rad):
            raise ValueError('Expected six finite joints')
        transform = self.wood_t_base.copy()
        for (origin, axis), angle in zip(self.joints, np.asarray(joints_rad) + self.model_offsets_rad):
            motion = np.eye(4)
            motion[:3, :3] = _rotation(axis, angle)
            transform = transform @ origin @ motion
        return transform

    def check(self, joints_rad):
        xyz = self.jaw_tip_wood_mm(joints_rad)
        self.check_xyz(xyz)
        return xyz

    def check_xyz(self, xyz):
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            raise ValueError('Expected finite jaw-tip XYZ')
        for index, axis in enumerate('XYZ'):
            if not self.minimum_mm[index] <= xyz[index] <= self.maximum_mm[index]:
                raise ValueError(f'Jaw-tip {axis}={xyz[index]:.1f} mm outside '
                                 f'[{self.minimum_mm[index]:.1f}, '
                                 f'{self.maximum_mm[index]:.1f}] mm')
        radius = math.hypot(xyz[0]-self.j1_xy_mm[0], xyz[1]-self.j1_xy_mm[1])
        if radius > self.max_xy_radius_mm:
            raise ValueError(f'Jaw-tip XY radius={radius:.1f} mm exceeds '
                             f'{self.max_xy_radius_mm:.1f} mm from left J1')
