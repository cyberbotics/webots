# Copyright 1996-2026 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Test that the URDF export contains the mass, center of mass and inertia matrix of the solids having a Physics node."""

import math
import xml.etree.ElementTree as ET
from wbTSUtils import TestSuiteRobot

robot = TestSuiteRobot()


def box_inertia(mass, x, y, z):
    """Return the inertia matrix of a box about its center."""
    return [[mass * (y * y + z * z) / 12, 0, 0], [0, mass * (x * x + z * z) / 12, 0], [0, 0, mass * (x * x + y * y) / 12]]


def rotate_inertia(inertia, angle):
    """Return R * inertia * R^T, where R is a rotation of angle about the z axis."""
    c, s = math.cos(angle), math.sin(angle)
    r = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return [[sum(r[i][k] * inertia[k][m] * r[j][m] for k in range(3) for m in range(3)) for j in range(3)] for i in range(3)]


# expected mass, center of mass in the URDF link frame (located at the joint anchor) and inertia matrix about the center of mass
EXPECTED = {
    # density 1000 and a 0.2 x 0.1 x 0.05 box translated by (0.05, 0, 0.02)
    'base_link': (1.0, [0.05, 0, 0.02], box_inertia(1.0, 0.2, 0.1, 0.05)),
    # custom inertia matrix, the solid is 0.1 m above the anchor of its joint
    'link B': (2.0, [0.01, 0.02, 0.13], [[0.2, 0.01, 0.02], [0.01, 0.3, 0.03], [0.02, 0.03, 0.4]]),
    # box rotated by 0.5 rad, the solid is rotated by 0.3 rad about x and 0.1 m away from the anchor of its joint
    'link C': (3.0, [0, 0.1 * math.cos(0.3), -0.1 * math.sin(0.3)], rotate_inertia(box_inertia(3.0, 0.3, 0.1, 0.1), 0.5)),
    # center of mass given in the Physics node, the solid is 0.05 m away from the anchor of its joint
    'link D': (1.0, [0.15, 0, 0], box_inertia(1.0, 0.1, 0.2, 0.3)),
}

robot.step(int(robot.getBasicTimeStep()))
urdf = ET.fromstring(robot.getUrdf())
errors = []
for link in urdf.findall('link'):
    name = link.get('name')
    inertial = link.find('inertial')
    if name not in EXPECTED:
        if inertial is not None:
            errors.append(f'link "{name}" has no Physics node but has an inertial element')
        continue
    if inertial is None:
        errors.append(f'link "{name}" has no inertial element')
        continue
    mass, center_of_mass, inertia = EXPECTED.pop(name)

    inertial_mass = inertial.find('mass')
    inertial_mass = inertial_mass.get('value') if inertial_mass is not None else None
    if inertial_mass is None:
        errors.append(f'link "{name}" has no inertial mass')
        continue

    exported_mass = float(inertial_mass)

    origin = inertial.find('origin')
    origin = origin.get('xyz') if origin is not None else None
    if origin is None:
        errors.append(f'link "{name}" has no origin')
        continue

    exported_center_of_mass = [float(v) for v in origin.split()]

    exported_inertia = inertial.find('inertia')
    if exported_inertia is None:
        errors.append(f'link "{name}" has no inertia')
        continue

    i = {k: float(v) for k, v in exported_inertia.attrib.items()}
    exported_inertia = [[i['ixx'], i['ixy'], i['ixz']], [i['ixy'], i['iyy'], i['iyz']], [i['ixz'], i['iyz'], i['izz']]]
    if abs(exported_mass - mass) > 1e-6:
        errors.append(f'link "{name}": mass {exported_mass} instead of {mass}')
    if max(abs(a - b) for a, b in zip(exported_center_of_mass, center_of_mass)) > 1e-6:
        errors.append(f'link "{name}": center of mass {exported_center_of_mass} instead of {center_of_mass}')
    if max(abs(exported_inertia[r][c] - inertia[r][c]) for r in range(3) for c in range(3)) > 1e-8:
        errors.append(f'link "{name}": inertia matrix {exported_inertia} instead of {inertia}')
for name in EXPECTED:
    errors.append(f'link "{name}" is missing')

robot.assertFalse(errors, '; '.join(errors))
robot.sendSuccess()
