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

"""Send the text checked by the python_non_ascii_text controller."""

from controller import Robot

TIME_STEP = 32

robot = Robot()
emitter = robot.getDevice('emitter')

for _ in range(5):  # let the receiver be enabled
    robot.step(TIME_STEP)

for text in ['hello', '\u00e9', '20 \u00b0C', '\u0633\u0644\u0627\u0645']:
    emitter.send(text)

while robot.step(TIME_STEP) != -1:
    pass
