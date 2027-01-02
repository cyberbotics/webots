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

"""Test the methods of the Proto class on the PROTO hierarchy of a node."""

import os
import sys
from controller import Field, Supervisor

TEST_NAME = os.path.splitext(os.path.basename(sys.argv[0]))[0]
RESULTS_FILENAME = '../../../output.txt'

# The PROTO types of the HIERARCHY node, from the outermost to the base one, with their fields in order.
EXPECTED_HIERARCHY = [
    ('SolidProtoHierarchy', ['translationStep', 'internalTranslationStep', 'internalField1', 'internalField2', 'ucField4']),
    ('SolidProtoHierarchyInternal', ['translationStep', 'rotationStep', 'children', 'ucField1', 'ucField2', 'ucField3']),
    ('SolidProtoHierarchyBase', ['translationStep', 'rotationStep', 'children', 'ucField1'])
]

robot = Supervisor()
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


def check(actual, expected, description):
    if actual != expected:
        finish('%s should be %r, not %r.' % (description, expected, actual))


def test_proto():
    if robot.getSelf().getProto() is not None:
        finish('getProto should return None for a node that is not a PROTO.')

    proto = robot.getFromDef('HIERARCHY').getProto()
    for i, (type_name, field_names) in enumerate(EXPECTED_HIERARCHY):
        if proto is None:
            finish('The PROTO "%s" was not found.' % type_name)
        check(proto.getTypeName(), type_name, 'The type name')
        check(proto.isDerived(), i < len(EXPECTED_HIERARCHY) - 1, 'isDerived of "%s"' % type_name)
        check(proto.getNumberOfFields(), len(field_names), 'The number of fields of "%s"' % type_name)
        for j, name in enumerate(field_names):
            for field in (proto.getFieldByIndex(j), proto.getField(name)):
                if field is None:
                    finish('The field "%s" of "%s" was not found.' % (name, type_name))
                check(field.getName(), name, 'The name of field %d of "%s"' % (j, type_name))
                check(field.getType(), Field.MF_NODE if name == 'children' else Field.SF_FLOAT,
                      'The type of the field "%s" of "%s"' % (name, type_name))
        proto = proto.getParent()
    if proto is not None:
        finish('getParent should return None for the base PROTO.')


notify(True)
try:
    test_proto()
except Exception as error:
    finish('%s: %s' % (type(error).__name__, error))
finish(None)
