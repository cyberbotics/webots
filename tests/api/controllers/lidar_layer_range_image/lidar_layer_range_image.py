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

"""Test that Lidar.getLayerRangeImage and Lidar.getRangeImageArray return the range image of each layer."""

from controller import Lidar
from wbTSUtils import TestSuiteRobot

TIME_STEP = 64

robot = TestSuiteRobot()

lidar = robot.getDevice('lidar')
assert robot.assertTypeIs(lidar, Lidar, f'"lidar" is a {type(lidar)}, not a Lidar.')
lidar.enable(TIME_STEP)
robot.step(TIME_STEP)
robot.step(TIME_STEP)

width = lidar.getHorizontalResolution()
layers = lidar.getNumberOfLayers()
image = lidar.getRangeImage()
assert robot.assertIsNotNone(image, 'getRangeImage returned None')
rows = [image[i * width:(i + 1) * width] for i in range(layers)]

# the test is only meaningful if the layers differ from each other
robot.assertFalse(all(row == rows[0] for row in rows), 'The layers of the range image should differ from each other.')

array = lidar.getRangeImageArray()
assert robot.assertIsNotNone(array, 'getRangeImageArray returned None')
robot.assertEqual(len(array), layers, 'getRangeImageArray should return %d layers, not %d.' % (layers, len(array)))

for i in range(layers):
    robot.assertEqual(lidar.getLayerRangeImage(i), rows[i],
                      'getLayerRangeImage(%d) should be %s, not %s.' % (i, rows[i], lidar.getLayerRangeImage(i)))
    robot.assertEqual(array[i], rows[i], 'getRangeImageArray()[%d] should be %s, not %s.' % (i, rows[i], array[i]))

# a layer that does not exist has no image
rangeImage = lidar.getLayerRangeImage(layers)
robot.assertIsNone(rangeImage, 'getLayerRangeImage(%d) should be None, not %s.' % (layers, rangeImage))

robot.sendSuccess()
