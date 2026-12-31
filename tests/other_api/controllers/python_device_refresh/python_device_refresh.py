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

"""Test that Robot.getDevice and Robot.getDeviceByIndex find devices imported after the controller started."""

from typing import cast

from controller import Camera, DistanceSensor, Field
from wbTSUtils import TestSuiteRobot

TIME_STEP = 64

robot = TestSuiteRobot()

devices_at_start = robot.getNumberOfDevices()

children = cast(Field, robot.getSelf().getField('children'))

# getDevice must find a device imported after startup on its own, before anything else refreshed the devices
children.importMFNodeFromString(-1, 'DistanceSensor { name "late_sensor" }')
robot.step(TIME_STEP)

robot.assertEqual(robot.getNumberOfDevices(), devices_at_start + 1,
                  'The number of devices should be %d after the first import, not %d.' %
                  (devices_at_start + 1, robot.getNumberOfDevices()))

sensor = robot.getDevice('late_sensor')
robot.assertIsNotNone(sensor, 'Robot.getDevice did not find the imported device "late_sensor".')
assert robot.assertTypeIs(sensor, DistanceSensor,
                          'Robot.getDevice returned a %s for "late_sensor", expected a DistanceSensor.'
                          % type(sensor).__name__)

# likewise getDeviceByIndex, before any getDevice call has refreshed the devices
children.importMFNodeFromString(-1, 'Camera { name "late_camera" width 4 height 4 recognition Recognition { } }')
robot.step(TIME_STEP)

robot.assertEqual(robot.getNumberOfDevices(), devices_at_start + 2,
                  'The number of devices should be %d after the second import, not %d.' %
                  (devices_at_start + 2, robot.getNumberOfDevices()))

try:
    camera = robot.getDeviceByIndex(devices_at_start + 1)
except KeyError:
    robot.sendErrorAndExit('Robot.getDeviceByIndex did not find the imported camera.')

assert robot.assertTypeIs(camera, Camera,
                          'Robot.getDeviceByIndex returned a %s for the imported camera, expected a Camera.'
                          % type(camera).__name__)
robot.assertTrue(camera is robot.getDevice('late_camera'),
                 'Robot.getDeviceByIndex and Robot.getDevice returned different objects for "late_camera".')

sensor.enable(samplingPeriod=TIME_STEP)
robot.step(TIME_STEP)
value = sensor.getValue()
robot.assertTypeIs(value, float, 'The imported sensor returned %r instead of a float.' % (value,))

camera.recognitionEnable(samplingPeriod=TIME_STEP)
robot.assertEqual(camera.getRecognitionSamplingPeriod(), TIME_STEP,
                  'The imported camera did not enable recognition with the requested sampling period.')

robot.sendSuccess()
