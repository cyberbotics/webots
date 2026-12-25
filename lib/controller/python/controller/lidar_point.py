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

import struct


class LidarPoint:
    def __init__(self, data: bytes, offset: int) -> None:
        t = struct.unpack_from('fffif', data, offset * 20)
        self.x: float = t[0]
        self.y: float = t[1]
        self.z: float = t[2]
        self.layer: int = t[3]
        self.time: float = t[4]

    @property
    def layer_id(self) -> int:
        return self.layer

    @layer_id.setter
    def layer_id(self, value: int) -> None:
        self.layer = value
