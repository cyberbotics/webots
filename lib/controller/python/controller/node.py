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

import ctypes
from .wb import wb
from .constants import constant
from .field import Field
from .proto import Proto
import struct
import typing


class ContactPoint:
    def __init__(self, point):
        self.point = point[0:3]
        self.node_id = point[3]

    def getPoint(self):
        return self.point

    def getNodeId(self):
        return self.node_id


class Node:
    pass


class Node:
    wb.wb_supervisor_node_get_root.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_selected.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_from_def.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_proto.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_field.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_field_by_index.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_base_node_field.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_base_node_field_by_index.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_self.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_from_device.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_from_id.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_parent_node.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_from_proto_def.restype = ctypes.c_void_p
    wb.wb_supervisor_node_get_type_name.restype = ctypes.c_char_p
    wb.wb_supervisor_node_get_base_type_name.restype = ctypes.c_char_p
    wb.wb_supervisor_node_export_string.restype = ctypes.c_char_p
    wb.wb_supervisor_node_get_def.restype = ctypes.c_char_p
    wb.wb_supervisor_node_get_position.restype = ctypes.POINTER(ctypes.c_double)
    wb.wb_supervisor_node_get_orientation.restype = ctypes.POINTER(ctypes.c_double)
    wb.wb_supervisor_node_get_pose.restype = ctypes.POINTER(ctypes.c_double)
    wb.wb_supervisor_node_get_center_of_mass.restype = ctypes.POINTER(ctypes.c_double)
    wb.wb_supervisor_node_get_contact_points.restype = ctypes.POINTER(ctypes.c_ubyte)
    wb.wb_supervisor_node_get_velocity.restype = ctypes.POINTER(ctypes.c_double)

    def __init__(self, DEF: typing.Optional[str] = None, tag: typing.Optional[int] = None, id: typing.Optional[int] = None,
                 selected: typing.Optional[bool] = None, ref: typing.Optional[int] = None):
        if ref is None:
            if id is None:
                if tag is None:
                    if DEF is None:
                        if selected is None:
                            ref = wb.wb_supervisor_node_get_root()
                        else:
                            ref = wb.wb_supervisor_node_get_selected()
                    else:
                        ref = wb.wb_supervisor_node_get_from_def(str.encode(DEF))
                else:
                    if tag == 0:
                        ref = wb.wb_supervisor_node_get_self()
                    else:
                        ref = wb.wb_supervisor_node_get_from_device(tag)
            else:
                ref = wb.wb_supervisor_node_get_from_id(id)
        self._ref = ctypes.c_void_p(ref)

    def getDef(self) -> str:
        return self.DEF

    def getId(self) -> int:
        return self.id

    def getParentNode(self) -> typing.Optional['Node']:
        node = wb.wb_supervisor_node_get_parent_node(self._ref)
        return Node(ref=node) if node else None

    def isProto(self) -> bool:
        return wb.wb_supervisor_node_is_proto(self._ref) != 0

    def getProto(self) -> typing.Optional[Proto]:
        proto = wb.wb_supervisor_node_get_proto(self._ref)
        return Proto(proto) if proto else None

    def getFromProtoDef(self, DEF: str) -> typing.Optional['Node']:
        node = wb.wb_supervisor_node_get_from_proto_def(self._ref, str.encode(DEF))
        return Node(ref=node) if node else None

    def getType(self) -> int:
        return self.type

    def getTypeName(self) -> str:
        return self.type_name

    def getBaseTypeName(self) -> str:
        return self.base_type_name

    def remove(self):
        wb.wb_supervisor_node_remove(self._ref)

    def exportString(self):
        return wb.wb_supervisor_node_export_string(self._ref).decode()

    def getField(self, fieldName: str) -> typing.Optional[Field]:
        field = wb.wb_supervisor_node_get_field(self._ref, str.encode(fieldName))
        return Field(field) if field else None

    def getFieldByIndex(self, index: int) -> typing.Optional[Field]:
        field = wb.wb_supervisor_node_get_field_by_index(self._ref, index)
        return Field(field) if field else None

    def getNumberOfFields(self) -> int:
        return self.number_of_fields

    def getBaseNodeField(self, fieldName: str) -> typing.Optional[Field]:
        field = wb.wb_supervisor_node_get_base_node_field(self._ref, str.encode(fieldName))
        return Field(field) if field else None

    def getBaseNodeFieldByIndex(self, index: int) -> typing.Optional[Field]:
        field = wb.wb_supervisor_node_get_base_node_field_by_index(self._ref, index)
        return Field(field) if field else None

    def getNumberOfBaseNodeFields(self) -> int:
        return self.number_of_base_node_fields

    def getPosition(self) -> typing.List[float]:
        p = wb.wb_supervisor_node_get_position(self._ref)
        return [p[0], p[1], p[2]]

    def getOrientation(self) -> typing.List[float]:
        o = wb.wb_supervisor_node_get_orientation(self._ref)
        return [o[0], o[1], o[2], o[3], o[4], o[5], o[6], o[7], o[8]]

    def getPose(self, fromNode: typing.Optional['Node'] = None) -> typing.List[float]:
        fromNodeRef = fromNode._ref if fromNode else None
        p = wb.wb_supervisor_node_get_pose(self._ref, fromNodeRef)
        return [p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11], p[12], p[13], p[14], p[15]]

    def enablePoseTracking(self, samplingPeriod: int, fromNode: typing.Optional['Node'] = None):
        fromNodeRef = fromNode._ref if fromNode else None
        wb.wb_supervisor_node_enable_pose_tracking(self._ref, samplingPeriod, fromNodeRef)

    def disablePoseTracking(self, fromNode: typing.Optional['Node'] = None):
        fromNodeRef = fromNode._ref if fromNode else None
        wb.wb_supervisor_node_disable_pose_tracking(self._ref, fromNodeRef)

    def getCenterOfMass(self) -> typing.List[float]:
        c = wb.wb_supervisor_node_get_center_of_mass(self._ref)
        return [c[0], c[1], c[2]]

    def getContactPoints(self, includeDescendants: bool = False) -> typing.List[ContactPoint]:
        size = ctypes.c_int(0)
        p = wb.wb_supervisor_node_get_contact_points(self._ref, 1 if includeDescendants else 0, ctypes.byref(size))
        format_size = 32  # the C compiler adds some padding to the struct, so that its actual size is not 28 as it seems
        points = bytes(p[0:format_size * size.value])
        contact_points = []
        for i in range(size.value):
            contact_points.append(ContactPoint(struct.unpack_from('3di', points, format_size * i)))
        return contact_points

    def enableContactPointsTracking(self, samplingPeriod: int, includeDescendants: bool = False):
        wb.wb_supervisor_node_enable_contact_points_tracking(self._ref, samplingPeriod, 1 if includeDescendants else 0)

    def disableContactPointsTracking(self, includeDescendants: bool = False):
        # includeDescendants is kept for backwards compatibility, but should not be used in new code
        wb.wb_supervisor_node_disable_contact_points_tracking(self._ref)

    def getStaticBalance(self) -> bool:
        return wb.wb_supervisor_node_get_static_balance(self._ref) != 0

    def getVelocity(self) -> typing.List[float]:
        v = wb.wb_supervisor_node_get_velocity(self._ref)
        return [v[0], v[1], v[2], v[3], v[4], v[5]]

    def setVelocity(self, velocity: typing.List[float]):
        wb.wb_supervisor_node_set_velocity(self._ref, (ctypes.c_double * 6)(*velocity))

    def saveState(self, stateName: str):
        wb.wb_supervisor_node_save_state(self._ref, str.encode(stateName))

    def loadState(self, stateName: str):
        wb.wb_supervisor_node_load_state(self._ref, str.encode(stateName))

    def resetPhysics(self):
        wb.wb_supervisor_node_reset_physics(self._ref)

    def setJointPosition(self, position: float, index: int = 1):
        wb.wb_supervisor_node_set_joint_position(self._ref, ctypes.c_double(position), index)

    def restartController(self):
        wb.wb_supervisor_node_restart_controller(self._ref)

    def moveViewpoint(self):
        wb.wb_supervisor_node_move_viewpoint(self._ref)

    def setVisibility(self, fromNode: Node, visible: bool):
        wb.wb_supervisor_node_set_visibility(self._ref, fromNode._ref, 1 if visible else 0)

    def addForce(self, force: typing.List[float], relative: bool):
        wb.wb_supervisor_node_add_force(self._ref, (ctypes.c_double * 3)(*force), 1 if relative else 0)

    def addForceWithOffset(self, force: typing.List[float], offset: typing.List[float], relative: bool):
        wb.wb_supervisor_node_add_force_with_offset(self._ref, (ctypes.c_double * 3)(*force), (ctypes.c_double * 3)(*offset),
                                                    1 if relative else 0)

    def addTorque(self, torque: typing.List[float], relative: bool):
        wb.wb_supervisor_node_add_torque(self._ref, (ctypes.c_double * 3)(*torque), 1 if relative else 0)

    @property
    def DEF(self) -> str:
        return wb.wb_supervisor_node_get_def(self._ref).decode()

    @property
    def id(self) -> int:
        return wb.wb_supervisor_node_get_id(self._ref)

    @property
    def type(self) -> int:
        return wb.wb_supervisor_node_get_type(self._ref)

    @property
    def type_name(self) -> str:
        return wb.wb_supervisor_node_get_type_name(self._ref).decode()

    @property
    def base_type_name(self) -> str:
        return wb.wb_supervisor_node_get_base_type_name(self._ref).decode()

    @property
    def number_of_fields(self) -> int:
        return wb.wb_supervisor_node_get_number_of_fields(self._ref)

    @property
    def number_of_base_node_fields(self) -> int:
        return wb.wb_supervisor_node_get_number_of_base_node_fields(self._ref)


    NO_NODE = constant('NODE_NO_NODE')
    APPEARANCE = constant('NODE_APPEARANCE')
    BACKGROUND = constant('NODE_BACKGROUND')
    BILLBOARD = constant('NODE_BILLBOARD')
    BOX = constant('NODE_BOX')
    CAD_SHAPE = constant('NODE_CAD_SHAPE')
    CAPSULE = constant('NODE_CAPSULE')
    COLOR = constant('NODE_COLOR')
    CONE = constant('NODE_CONE')
    COORDINATE = constant('NODE_COORDINATE')
    CYLINDER = constant('NODE_CYLINDER')
    DIRECTIONAL_LIGHT = constant('NODE_DIRECTIONAL_LIGHT')
    ELEVATION_GRID = constant('NODE_ELEVATION_GRID')
    FOG = constant('NODE_FOG')
    GROUP = constant('NODE_GROUP')
    IMAGE_TEXTURE = constant('NODE_IMAGE_TEXTURE')
    INDEXED_FACE_SET = constant('NODE_INDEXED_FACE_SET')
    INDEXED_LINE_SET = constant('NODE_INDEXED_LINE_SET')
    MATERIAL = constant('NODE_MATERIAL')
    MESH = constant('NODE_MESH')
    MUSCLE = constant('NODE_MUSCLE')
    NORMAL = constant('NODE_NORMAL')
    PBR_APPEARANCE = constant('NODE_PBR_APPEARANCE')
    PLANE = constant('NODE_PLANE')
    POINT_LIGHT = constant('NODE_POINT_LIGHT')
    POINT_SET = constant('NODE_POINT_SET')
    SHAPE = constant('NODE_SHAPE')
    SPHERE = constant('NODE_SPHERE')
    SPOT_LIGHT = constant('NODE_SPOT_LIGHT')
    TEXTURE_COORDINATE = constant('NODE_TEXTURE_COORDINATE')
    TEXTURE_TRANSFORM = constant('NODE_TEXTURE_TRANSFORM')
    TRANSFORM = constant('NODE_TRANSFORM')
    VIEWPOINT = constant('NODE_VIEWPOINT')
    ROBOT = constant('NODE_ROBOT')
    ACCELEROMETER = constant('NODE_ACCELEROMETER')
    ALTIMETER = constant('NODE_ALTIMETER')
    BRAKE = constant('NODE_BRAKE')
    CAMERA = constant('NODE_CAMERA')
    COMPASS = constant('NODE_COMPASS')
    CONNECTOR = constant('NODE_CONNECTOR')
    DISPLAY = constant('NODE_DISPLAY')
    DISTANCE_SENSOR = constant('NODE_DISTANCE_SENSOR')
    EMITTER = constant('NODE_EMITTER')
    GPS = constant('NODE_GPS')
    GYRO = constant('NODE_GYRO')
    INERTIAL_UNIT = constant('NODE_INERTIAL_UNIT')
    LED = constant('NODE_LED')
    LIDAR = constant('NODE_LIDAR')
    LIGHT_SENSOR = constant('NODE_LIGHT_SENSOR')
    LINEAR_MOTOR = constant('NODE_LINEAR_MOTOR')
    PEN = constant('NODE_PEN')
    POSITION_SENSOR = constant('NODE_POSITION_SENSOR')
    RADAR = constant('NODE_RADAR')
    RANGE_FINDER = constant('NODE_RANGE_FINDER')
    RECEIVER = constant('NODE_RECEIVER')
    ROTATIONAL_MOTOR = constant('NODE_ROTATIONAL_MOTOR')
    SKIN = constant('NODE_SKIN')
    SPEAKER = constant('NODE_SPEAKER')
    TOUCH_SENSOR = constant('NODE_TOUCH_SENSOR')
    VACUUM_GRIPPER = constant('NODE_VACUUM_GRIPPER')
    BALL_JOINT = constant('NODE_BALL_JOINT')
    BALL_JOINT_PARAMETERS = constant('NODE_BALL_JOINT_PARAMETERS')
    CHARGER = constant('NODE_CHARGER')
    CONTACT_PROPERTIES = constant('NODE_CONTACT_PROPERTIES')
    DAMPING = constant('NODE_DAMPING')
    FLUID = constant('NODE_FLUID')
    FOCUS = constant('NODE_FOCUS')
    HINGE_JOINT = constant('NODE_HINGE_JOINT')
    HINGE_JOINT_PARAMETERS = constant('NODE_HINGE_JOINT_PARAMETERS')
    HINGE_2_JOINT = constant('NODE_HINGE_2_JOINT')
    IMMERSION_PROPERTIES = constant('NODE_IMMERSION_PROPERTIES')
    JOINT_PARAMETERS = constant('NODE_JOINT_PARAMETERS')
    LENS = constant('NODE_LENS')
    LENS_FLARE = constant('NODE_LENS_FLARE')
    PHYSICS = constant('NODE_PHYSICS')
    RECOGNITION = constant('NODE_RECOGNITION')
    SLIDER_JOINT = constant('NODE_SLIDER_JOINT')
    SLOT = constant('NODE_SLOT')
    SOLID = constant('NODE_SOLID')
    SOLID_REFERENCE = constant('NODE_SOLID_REFERENCE')
    TRACK = constant('NODE_TRACK')
    TRACK_WHEEL = constant('NODE_TRACK_WHEEL')
    WORLD_INFO = constant('NODE_WORLD_INFO')
    ZOOM = constant('NODE_ZOOM')
    MICROPHONE = constant('NODE_MICROPHONE')
    RADIO = constant('NODE_RADIO')

wb.wb_supervisor_field_get_mf_node.restype = ctypes.c_void_p
wb.wb_supervisor_field_get_sf_node.restype = ctypes.c_void_p


def getSFNode(self) -> typing.Optional[Node]:
    node = wb.wb_supervisor_field_get_sf_node(self._ref)
    return Node(ref=node) if node else None


def getMFNode(self, index: int) -> typing.Optional[Node]:
    node = wb.wb_supervisor_field_get_mf_node(self._ref, index)
    return Node(ref=node) if node else None


Field.getSFNode = getSFNode
Field.getMFNode = getMFNode
