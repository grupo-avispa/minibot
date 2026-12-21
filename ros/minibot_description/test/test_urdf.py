# Copyright (c) 2026 Guillermo J. Martos Aguilera
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0
"""Checks the model: tree, meshes, masses, inertias and the frames used by the rest."""

from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro

PKG = Path(__file__).resolve().parents[1]
CALIBRATION = (PKG / 'urdf' / 'minibot_calibration.xacro').read_text()


def calibration(name):
    """Value of a xacro property of the calibration file."""
    return re.search(r'name="%s"\s+value="([^"]+)"' % name, CALIBRATION).group(1)


@pytest.fixture(scope='module')
def urdf():
    return ET.fromstring(xacro.process_file(str(PKG / 'urdf' / 'minibot.xacro')).toxml())


def test_tree(urdf):
    links = {link.get('name') for link in urdf.iter('link')}
    children = {j.find('child').get('link') for j in urdf.iter('joint')}
    assert links - children == {'base_link'}, 'base_link must be the only root'
    for name in ('base_footprint', 'laser_link', 'imu_link', 'battery_link', 'pcb_link',
                 'caster_front_link', 'caster_rear_link'):
        assert name in links
    assert 'lidar_link' not in links, 'the LiDAR is a single link: laser_link'


def test_wheel_joints_match_firmware(urdf):
    joints = {j.get('name'): j for j in urdf.iter('joint')}
    for side, sign in (('left', 1), ('right', -1)):
        j = joints['wheel_%s_joint' % side]  # nombres de /joint_states del ESP32
        assert j.get('type') == 'continuous'
        assert j.find('axis').get('xyz') == '0 1 0'
        y = float(j.find('origin').get('xyz').split()[1])
        assert y == pytest.approx(sign * float(calibration('wheel_y')))


def test_meshes_exist(urdf):
    for m in urdf.iter('mesh'):
        assert (PKG / 'meshes' / m.get('filename').split('/')[-1]).is_file(), m.get('filename')


def test_inertials_are_physical(urdf):
    total = 0.0
    for link in urdf.iter('link'):
        inertial = link.find('inertial')
        if link.find('visual') is None:
            assert inertial is None, '%s is a frame: no mass' % link.get('name')
            continue
        assert inertial is not None, '%s has geometry but no mass' % link.get('name')
        mass = float(inertial.find('mass').get('value'))
        i = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        tensor = np.array([[i['ixx'], i['ixy'], i['ixz']], [i['ixy'], i['iyy'], i['iyz']],
                           [i['ixz'], i['iyz'], i['izz']]])
        ev = np.linalg.eigvalsh(tensor)
        assert mass > 0 and np.all(ev > 0), link.get('name')
        assert ev[0] + ev[1] >= ev[2] * 0.999, 'triangle inequality: %s' % link.get('name')
        total += mass
    assert 0.9 < total < 1.4, 'total mass %.3f kg out of range' % total


def test_lidar_zero_is_calibrated_value(urdf):
    j = next(j for j in urdf.iter('joint') if j.find('child').get('link') == 'laser_link')
    yaw = float(j.find('origin').get('rpy').split()[2])
    assert yaw == pytest.approx(float(calibration('lidar_zero_yaw')))


def test_lidar_meshes_keep_the_cad_orientation(urdf):
    laser = next(link for link in urdf.iter('link') if link.get('name') == 'laser_link')
    joint = next(j for j in urdf.iter('joint') if j.find('child').get('link') == 'laser_link')
    assert joint.find('parent').get('link') == 'base_link'
    xyz = [float(v) for v in joint.find('origin').get('xyz').split()]
    assert xyz == pytest.approx([float(v) for v in calibration('lidar_xyz').split()])
    joint_yaw = float(joint.find('origin').get('rpy').split()[2])
    for visual in laser.iter('visual'):
        mesh_yaw = float(visual.find('origin').get('rpy').split()[2])
        assert joint_yaw + mesh_yaw == pytest.approx(0.0), 'the mesh turns with the frame'
