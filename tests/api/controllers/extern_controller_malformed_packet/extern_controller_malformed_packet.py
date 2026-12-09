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

"""Test that Webots keeps running when it receives packets that the controller library never sends.

This controller connects to the TCP port of Webots as the extern controller of the "target" robot and sends it invalid
packets. Webots used to loop forever on some of them, starting with the first one: the steps of this controller that
follow were then never answered and the test suite had to terminate Webots.
"""

import os
import re
import socket
import struct
import sys
from controller import Robot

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


def packet(messages):
    """Return a Webots packet: its size, the duration of the step (none) and the messages for the robot and its devices."""
    return struct.pack('<II', 8 + len(messages), 0) + messages


def message(tag, size, requests):
    """Return the requests for a device, or for the robot if the tag is 0, preceded by this tag and the size announced."""
    return struct.pack('<Hi', tag, size) + requests


UNKNOWN_COMMAND = bytes([200])  # neither a command of the robot nor, the target not being a supervisor, of a supervisor
C_SET_SAMPLING_PERIOD = bytes([1])  # a command of the robot which has no argument and no effect

PACKETS = {
    'a command unknown to the robot': packet(message(0, 1, UNKNOWN_COMMAND)),
    'a message shorter than the size it announces': packet(message(0, 100, C_SET_SAMPLING_PERIOD)),
    'a message announcing a negative size': packet(message(0, -5, C_SET_SAMPLING_PERIOD)),
    'an empty message': packet(message(0, 0, b'') + message(0, 1, C_SET_SAMPLING_PERIOD)),
    'a truncated message header': packet(struct.pack('<H', 0) + b'\x01')
}

notify(True)
robot.step(TIME_STEP)  # the TCP server does not accept extern controllers before the world is ready

# The folder of a Webots instance is named after its TCP port, which is not the default one when several instances run.
port = int(re.search(r'(\d+)[/\\]*$', os.environ['WEBOTS_INSTANCE_PATH']).group(1))
try:
    client = socket.create_connection(('127.0.0.1', port), timeout=30)
    client.sendall(b'CTR\n')  # no robot name is needed: the target is the only robot with an extern controller
    reply = b''
    while len(reply) < len(b'CONNECTED') and b'CONNECTED'.startswith(reply):
        data = client.recv(64)
        if not data:
            break
        reply += data
except OSError as e:
    finish('Cannot connect to Webots on port %d as an extern controller: %s.' % (port, e))
if reply != b'CONNECTED':
    finish('Webots replied "%s" instead of "CONNECTED" to the extern controller connecting on port %d.' %
           (reply.decode(errors='replace'), port))

# The packets are sent after the reply was received: Webots is then waiting for the first packet of the extern controller.
for description, data in PACKETS.items():
    try:
        client.sendall(data)
    except OSError as e:
        finish('Cannot send the packet with %s: %s.' % (description, e))
    # Webots handles the packet before it answers these steps, which never return if it is stuck.
    for _ in range(3):
        robot.step(TIME_STEP)

client.close()
finish(None)
