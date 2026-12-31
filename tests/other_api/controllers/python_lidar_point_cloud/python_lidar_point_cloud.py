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

"""Test the Python lidar point cloud getters, including unavailable data and buffer decoding."""

import math
import struct
from controller import Lidar
from wbTSUtils import TestSuiteRobot

TIME_STEP = 64

robot = TestSuiteRobot()


def point_values(point):
    return (point.x, point.y, point.z, point.layer, point.time)


def same_points(actual, expected):
    # Rays that do not hit an object can contain non-finite coordinates.
    return len(actual) == len(expected) and all(
        all(a == b or (math.isnan(a) and math.isnan(b)) for a, b in zip(point, other))
        for point, other in zip(actual, expected)
    )


lidar = robot.getDevice('lidar')
assert robot.assertTypeIs(lidar, Lidar, f'"lidar" is a {type(lidar)}, not a Lidar.')
lidar.enable(TIME_STEP)
lidar.enablePointCloud()

# The C API has not mapped the image data before the first step.
robot.assertIsNone(lidar.getRangeImage(), 'getRangeImage should return None before the first step.')
robot.assertIsNone(lidar.getRangeImageArray(), 'getRangeImageArray should return None before the first step.')
robot.assertIsNone(lidar.getLayerRangeImage(0), 'getLayerRangeImage should return None before the first step.')
for data_type in ('list', 'buffer'):
    robot.assertIsNone(lidar.getPointCloud(data_type), 'getPointCloud should return None before the first step.')
    robot.assertIsNone(lidar.getLayerPointCloud(0, data_type), 'getLayerPointCloud should return None before the first step.')

res = robot.step(TIME_STEP)
robot.assertNotEqual(res, -1, 'The simulation ended before the first sample.')

count = lidar.getNumberOfPoints()
width = lidar.getHorizontalResolution()
layers = lidar.getNumberOfLayers()

robot.assertEqual(count, width * layers, 'The number of points should include every layer.')
rangeImage = lidar.getRangeImage()
assert robot.assertIsNotNone(rangeImage, 'getRangeImage returned None.')
robot.assertEqual(len(rangeImage), count, 'The range image should contain one value per point.')

points = lidar.getPointCloud()
buffer = lidar.getPointCloud(data_type='buffer')
assert robot.assertTypeIs(points, list, 'The point cloud is not a list.')
robot.assertEqual(len(points), count, 'The list should contain every point.')
assert robot.assertTypeIs(buffer, bytes, 'The buffer is not a byte array')
robot.assertEqual(len(buffer), 20 * count, 'The buffer should contain 20 bytes per point.')
values = [point_values(point) for point in points]
robot.assertTrue(same_points(values, list(struct.iter_unpack('fffif', buffer))), 'List and buffer points should match.')
robot.assertTrue(any(all(math.isfinite(v) for v in point[:3]) and any(v != 0 for v in point[:3]) for point in values),
                 'The test scene should produce a sampled, finite point.')

for layer in range(layers):
    start = layer * width
    end = start + width
    layer_points = lidar.getLayerPointCloud(layer)
    layer_buffer = lidar.getLayerPointCloud(layer, data_type='buffer')
    assert robot.assertIsNotNone(layer_points, 'getLayerPointCloud returned None.')
    robot.assertTrue(same_points([point_values(point) for point in layer_points], values[start:end]),
                     'Layer %d should match the corresponding full-cloud slice.' % layer)
    robot.assertEqual(layer_buffer, buffer[20 * start:20 * end], 'Layer %d buffers should match.' % layer)

for data_type in ('list', 'buffer'):
    for layer in (-1, layers):
        robot.assertIsNone(lidar.getLayerPointCloud(layer, data_type), 'An invalid layer should return None.')
robot.assertIsNone(lidar.getPointCloud(data_type='invalid'), 'An invalid data_type should return None.')
robot.assertIsNone(lidar.getLayerPointCloud(0, data_type='invalid'), 'An invalid layer data_type should return None.')

lidar.disablePointCloud()
for data_type in ('list', 'buffer'):
    robot.assertIsNone(lidar.getPointCloud(data_type), 'A disabled point cloud should return None.')
    robot.assertIsNone(lidar.getLayerPointCloud(0, data_type), 'A disabled layer point cloud should return None.')
lidar.enablePointCloud()
lidar.disable()
for data_type in ('list', 'buffer'):
    robot.assertIsNone(lidar.getPointCloud(data_type), 'A disabled lidar should have no point cloud.')
    robot.assertIsNone(lidar.getLayerPointCloud(0, data_type), 'A disabled lidar should have no layer point cloud.')


robot.sendSuccess()
