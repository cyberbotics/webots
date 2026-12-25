#!/usr/bin/env python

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

"""Test the Python wrapper of the PROTO references of the Supervisor API."""
import ctypes
import importlib
import os
import sys
import types
import unittest
from unittest import mock

PROTO_ADDRESS = 0x7f0123456780  # does not fit in a 32 bit integer


class TestPythonSupervisorProto(unittest.TestCase):
    """Unit test of the Proto class of the Python controller library."""

    def setUp(self):
        """Import the Proto class with a simulated controller library, so that Webots is not needed."""
        webots_home = os.path.normpath(os.environ['WEBOTS_HOME'])
        package = types.ModuleType('controller')
        package.__path__ = [os.path.join(webots_home, 'lib', 'controller', 'python', 'controller')]
        wb_module = types.ModuleType('controller.wb')
        wb_module.wb = self.wb = mock.MagicMock()
        constants_module = types.ModuleType('controller.constants')
        constants_module.constant = lambda name, type=int: 0
        modules = {'controller': package, 'controller.wb': wb_module, 'controller.constants': constants_module}
        patcher = mock.patch.dict(sys.modules, modules)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.Proto = importlib.import_module('controller.proto').Proto

    def test_reference_is_passed_as_pointer(self):
        """The controller library should receive the whole address: ctypes truncates Python integers to 32 bits."""
        self.wb.wb_supervisor_proto_get_parent.return_value = PROTO_ADDRESS + 64
        self.wb.wb_supervisor_proto_get_field.return_value = None
        self.wb.wb_supervisor_proto_get_field_by_index.return_value = None
        proto = self.Proto(PROTO_ADDRESS)
        proto.getTypeName()
        proto.getNumberOfFields()
        proto.isDerived()
        proto.getField('name')
        proto.getFieldByIndex(0)
        proto.getParent().getTypeName()
        for name, address in [('get_type_name', PROTO_ADDRESS), ('get_number_of_fields', PROTO_ADDRESS),
                              ('is_derived', PROTO_ADDRESS), ('get_field', PROTO_ADDRESS),
                              ('get_field_by_index', PROTO_ADDRESS), ('get_parent', PROTO_ADDRESS),
                              ('get_type_name', PROTO_ADDRESS + 64)]:
            function = getattr(self.wb, 'wb_supervisor_proto_' + name)
            references = [call.args[0] for call in function.call_args_list]
            self.assertTrue(all(isinstance(reference, ctypes.c_void_p) for reference in references),
                            msg='wb_supervisor_proto_%s() did not receive a pointer.' % name)
            self.assertIn(address, [reference.value for reference in references])


if __name__ == '__main__':
    unittest.main()
