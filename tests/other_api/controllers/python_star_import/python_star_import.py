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

"""Test that the documented 'from controller import *' form imports the API classes."""

from wbTSUtils import TestSuiteRobot

robot = TestSuiteRobot()

namespace = {}
try:
    # A literal star import would be reported by pyflakes, while this is exactly the documented usage to test.
    exec('from controller import *', namespace)
except Exception as e:
    robot.sendErrorAndExit('from controller import * raised %s: %s' % (type(e).__name__, e))

expected = [
    'Accelerometer', 'Altimeter', 'AnsiCodes', 'Brake', 'Camera', 'CameraRecognitionObject', 'Compass', 'Connector',
    'ContactPoint', 'Device', 'Display', 'DistanceSensor', 'Emitter', 'Field', 'GPS', 'Gyro', 'InertialUnit', 'Joystick',
    'Keyboard', 'LED', 'Lidar', 'LidarPoint', 'LightSensor', 'Motion', 'Motor', 'Mouse', 'MouseState', 'Node', 'Pen',
    'PositionSensor', 'Proto', 'Radar', 'RadarTarget', 'RangeFinder', 'Receiver', 'Robot', 'Skin', 'Speaker', 'Supervisor',
    'TouchSensor', 'VacuumGripper'
]
missing = [name for name in expected if name not in namespace]
robot.assertFalse(missing, 'The star import did not provide: ' + ', '.join(missing))

robot.sendSuccess()
