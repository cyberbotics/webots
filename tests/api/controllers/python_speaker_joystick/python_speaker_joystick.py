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

"""Test Speaker.setLanguage and Joystick.getModel."""

import os
import sys
from controller import Joystick, Robot

TIME_STEP = 32
TEST_NAME = os.path.splitext(os.path.basename(sys.argv[0]))[0]
RESULTS_FILENAME = '../../../output.txt'

robot = Robot()
emitter = robot.getDevice('ts_emitter')


def notify(running):
    emitter.send(f'ts {int(running)} {os.getpid()}'.encode())


def finish(message):
    success = message is None
    with open(RESULTS_FILENAME, 'a') as f:
        f.write('OK: ' + TEST_NAME + '\n' if success else 'FAILURE with ' + TEST_NAME + ': ' + message + '\n')
    print('OK: ' + TEST_NAME if success else 'FAILURE with ' + TEST_NAME + ': ' + message)
    notify(False)
    robot.step(0)  # flush the final packet now, the supervisor waits for it
    sys.exit(0 if success else 1)


notify(True)

speaker = robot.getDevice('speaker')
engine = speaker.getEngine()
if not speaker.setLanguage('de-DE'):
    finish('Speaker.setLanguage("de-DE") returned False.')
if speaker.getLanguage() != 'de-DE':
    finish('The speaker language should be "de-DE", not "%s".' % speaker.getLanguage())
if speaker.getEngine() != engine:
    finish('Speaker.setLanguage changed the engine to "%s".' % speaker.getEngine())

# The test machines usually have no joystick, in which case the model is None.
joystick = Joystick()
robot.step(TIME_STEP)
model = joystick.getModel()
if model is not None and not isinstance(model, str):
    finish('Joystick.getModel returned %r.' % (model,))

finish(None)
