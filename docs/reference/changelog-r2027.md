# Webots R2027 Change Log

## Webots R2027b
Released on ??.
  - Bug Fixes
    - Fixed the project's `.wbproj` file not being hidden on Windows when the project path contains non-ASCII characters ([#7157](https://github.com/cyberbotics/webots/pull/7157)).

## Webots R2027a Revision 1
Released on XXX XXth, 2026.
  - Bug Fixes
    - Fixed Webots getting stuck at startup on macOS when it receives no event from the system, for example when started minimized on a continuous integration machine ([#7152](https://github.com/cyberbotics/webots/pull/7152)).
    - Fixed objects partly or completely missing in the 3D view and in the images of the cameras, range-finders and lidars when Webots runs in a macOS virtual machine on Apple silicon, where OpenGL is only provided by a software renderer that fails to draw triangles extending beyond the viewport ([#7152](https://github.com/cyberbotics/webots/pull/7152)).

## Webots R2027a
Released on December 3rd, 2026.
  - New Features
    - Added the `wbenv` Javascript module for procedural protos to get environment variables ([#6793](https://github.com/cyberbotics/webots/pull/6793)).
  - New Robots
    - Added model of the [Robolab](https://robolab.unex.es/)'s P3Bot robot and two sample worlds ([#5973](https://github.com/cyberbotics/webots/pull/6919)).
    - Added [Kinova Gen3 7DoF](https://www.kinovarobotics.com/product/gen3-robot) manipulator ([#5973](https://github.com/cyberbotics/webots/pull/6919)).
    - Added a model of the TIAGo OMNI Base omnidirectional robot from [PAL Robotics](https://pal-robotics.com/) and a `base` field to the `Tiago`, `TiagoLite` and `Tiago++` robots to mount them on it ([#6093](https://github.com/cyberbotics/webots/pull/6093)).
      - **The `TiagoBase` PROTO was renamed to `TiagoPmb2Base` and moved from the `tiago_base` to the `tiago_pmb2_base` project folder, together with its `tiago_base` controller, now named `tiago_pmb2_base`: worlds and PROTO files referring to them need to be updated. A deprecated `TiagoBase` PROTO is kept for now so that existing worlds still load, but it comes without a default controller.**
  - Enhancements
    - Added the mass, center of mass and inertia matrix of the [Solid](solid.md) nodes having a [Physics](physics.md) node to the URDF export (`wb_robot_get_urdf`) ([#7095](https://github.com/cyberbotics/webots/pull/7095)).
    - Added support for Ubuntu 26.04 "Resolute Raccoon" ([#7014](https://github.com/cyberbotics/webots/pull/7014)).
    - Added proper `Accelerometer` and `Gyro` nodes for the KHR-3HV robot ([#6959](https://github.com/cyberbotics/webots/pull/6959)).
    - `WbCamera`, `WbContactProperties`, `WbMotor`, and `WbSkin` will now locally-download their resources if-necessary (like other nodes) when steaming or exporting to `w3d` ([#6856](https://github.com/cyberbotics/webots/pull/6856)).
    - Added implementations of `wbu_system_tmpdir` and `wbu_system_webots_instance_path` to the MATLAB API ([#6756](https://github.com/cyberbotics/webots/pull/6756)).
    - Added missing import libraries on Windows ([#6753](https://github.com/cyberbotics/webots/pull/6753)).
    - Added some missing function definitions to the existing Windows libraries ([#6753](https://github.com/cyberbotics/webots/pull/6753)).
    - Webots now prints the cause when it fails to create a memory-mapped file for a camera node ([#6896](https://github.com/cyberbotics/webots/pull/6896)).
    - Made the timestep algorithm more consistent when running in realtime mode ([#6898](https://github.com/cyberbotics/webots/pull/6898)).
    - Added support for HOME-relative paths in `EXTERNPROTO` declarations using the `home://` scheme, preserving them when saving worlds ([#7055](https://github.com/cyberbotics/webots/pull/7055)).
    - The `immersionProperties` field of the Clearpath Heron USV robot is now exported, so users can modify it without changing the proto file ([#6961](https://github.com/cyberbotics/webots/pull/6961)).
    - Added a Blender-style mouse mode for 3D viewport navigation, selectable via Tools > Preferences > General ([#6971](https://github.com/cyberbotics/webots/pull/6971)).
    - Added a `baseSlot` field to the Franka Emika `Panda` robot and aligned its joint position limits with Franka's specifications ([#7079](https://github.com/cyberbotics/webots/pull/7079)).
    - **`Transform` nodes with the default scale are no longer automatically converted to `Pose` nodes in world and PROTO files whose header declares Webots R2027a or later, so that a non-scaling `Transform` can be used on purpose; such files must use a `Pose` wherever a `Transform` is not allowed ([#7065](https://github.com/cyberbotics/webots/pull/7065)).**
    - Added the `arm_tool_link` frame of the official description to the arms of the `Tiago` and `Tiago++` robots, also exported to URDF ([#7129](https://github.com/cyberbotics/webots/pull/7129)).
    - Added a script to set up a Distrobox build environment on immutable Linux distributions (Fedora Atomic desktops, Bazzite, SteamOS) ([#7141](https://github.com/cyberbotics/webots/pull/7141)).
    - Reduced the memory used while loading a world: the mesh normals optional rendering is no longer built and discarded for every mesh ([#7047](https://github.com/cyberbotics/webots/pull/7047)).
    - Reduced the memory used by meshes: identical vertices are uploaded to the GPU once, and the CPU copy of the mesh data is freed after the upload ([#7048](https://github.com/cyberbotics/webots/pull/7048)).
  - Cleanup
    - **Removed `libController.a` and `libCppController.a` libraries on Windows. Please use `Controller.lib` and `CppController.lib` instead ([#6753](https://github.com/cyberbotics/webots/pull/6753)).**
    - Unified the timestep values used in the template controllers across all languages to use the truncated value returned by `wb_robot_get_basic_time_step()` ([#7013](https://github.com/cyberbotics/webots/pull/7013)).
  - Bug Fixes
    - Fixed the `tiago_hey5_hand` controller of the `tiago_hey5_hand.wbt` sample world of the TIAGo robot, which was not compiled ([#6093](https://github.com/cyberbotics/webots/pull/6093)).
    - Fixed the OSM importer rotating elevation terrain and placing imported buildings at zero altitude when using `--enable-3D` ([#7101](https://github.com/cyberbotics/webots/pull/7101)).
    - Fixed [Connector](connector.md) nodes snapping to a skewed orientation when one of the connectors is static or when their x-axes are already collinear ([#7138](https://github.com/cyberbotics/webots/pull/7138)).
    - Fixed the `highway_overtake` controller keeping a NaN steering command after an invalid GPS reading and the SUMO supervisor crashing on a vehicle with a non-finite position ([#7146](https://github.com/cyberbotics/webots/pull/7146)).
    - Fixed the `handSlot` of the ABB `Irb4600-40` robot, which was placed 50 mm beyond the flange, and set its joint velocity limits from the ABB specifications ([#7130](https://github.com/cyberbotics/webots/pull/7130)).
      - **Nodes in the `handSlot` of the IRB 4600 are now 50 mm closer to the wrist: worlds that compensated for the previous offset need to be updated. Its joints are also limited to the ABB axis speeds (175 to 360 deg/s instead of the default 10 rad/s): controllers relying on faster motions will be slower and get a warning if they request more.**
    - Fixed the joint position limits of the Niryo `Ned` robot to match the Niryo robot description, added its joint velocity limits, and kept the `joint_5` keyboard command of the `ned` and `ned_python` controllers within the new limits ([#7131](https://github.com/cyberbotics/webots/pull/7131)).
    - Fixed the orientation of the `wrist_left_ft_tool_link` of the `TiagoLeftArm` and the zero position of the `arm_1_joint` of the `TiagoFrontArm` ([#7142](https://github.com/cyberbotics/webots/pull/7142)).
    - Fixed extern controllers being disconnected and reported as exited after calling `wb_joystick_set_force_axis` ([#7136](https://github.com/cyberbotics/webots/pull/7136)).
    - Fixed the origins of [Connector](connector.md) nodes not meeting after snapping when the connectors had to be rotated to be aligned ([#7125](https://github.com/cyberbotics/webots/pull/7125)).
    - Fixed the x-axes of [Connector](connector.md) nodes being misaligned after snapping when one of the connectors is static ([#7143](https://github.com/cyberbotics/webots/pull/7143)).
    - Fixed Python controllers hanging at exit on Windows when stdout or stderr redirection is enabled ([#7123](https://github.com/cyberbotics/webots/pull/7123)).
    - Fixed controllers with stdout or stderr redirection blocking for good on Windows when printing more between two steps than the 1 KB their redirection pipe could hold, and getting only 1 KB of their output displayed per step on all platforms ([#7123](https://github.com/cyberbotics/webots/pull/7123)).
    - Fixed a crash on Windows when changing the `projection` field of a [Camera](camera.md) node while its controller is running ([#7122](https://github.com/cyberbotics/webots/pull/7122)).
    - Fixed [Connector](connector.md) and [VacuumGripper](vacuumgripper.md) nodes sometimes detaching right after locking, because the force of their joint was read before it was computed ([#7120](https://github.com/cyberbotics/webots/pull/7120)).
    - Fixed the vertex buffer of a [Skin](skin.md) mesh without normals being left mapped when its shadows are enabled ([#7121](https://github.com/cyberbotics/webots/pull/7121)).
    - Fixed the mesh of a [Skin](skin.md) node being rotated away from its skeleton on Windows when the up axis of its FBX file is not the y-axis ([#7119](https://github.com/cyberbotics/webots/pull/7119)).
    - Fixed the build on Windows with recent GCC versions ([#7115](https://github.com/cyberbotics/webots/pull/7115)).
    - Fixed the URDF export (`wb_robot_get_urdf`) placing the half-spheres of a `Capsule` along its y-axis instead of its z-axis ([#7098](https://github.com/cyberbotics/webots/pull/7098)).
    - Fixed the streaming server discarding the changes of fields that were not sent to the web viewers yet whenever a node was added to the world: when a supervisor set the translation of a node and then imported another node in the same step, the web viewer went on drawing the first one where it was ([#7109](https://github.com/cyberbotics/webots/pull/7109)).
    - Fixed Webots closing the connection of the remote (TCP) extern controllers and of the MJPEG streams after 10 seconds on Windows, where it is built with Qt 6.11.1 or later ([#7106](https://github.com/cyberbotics/webots/pull/7106)).
    - Fixed Webots crashing when a client sent only `GET` to its TCP port, and its HTTP server answering a request it had only received the beginning of ([#7106](https://github.com/cyberbotics/webots/pull/7106)).
    - Fixed the HTTP server of Webots answering a request with the previously requested file when a client sent several requests on the same connection, which could leave the web viewer or a robot window partially loaded when several files were requested at the same time ([#7105](https://github.com/cyberbotics/webots/pull/7105)).
    - Fixed the URDF export (`wb_robot_get_urdf`) ignoring a geometry set directly as `boundingObject`, exporting a `SliderJoint` with a `SolidReference` end point as a second parent of the referenced link, and giving tilted cameras a wrong orientation ([#7096](https://github.com/cyberbotics/webots/pull/7096)).
    - Fixed the robot window logging a "WebSocket error: Unknown message received" for every empty line of a message from the streaming server ([#7099](https://github.com/cyberbotics/webots/pull/7099)).
    - Fixed the W3D export leaving out empty `Group`, `Pose` and `Solid` nodes, so that a node a supervisor inserted into one of them while streaming landed at the root of the web viewer's scene ([#7099](https://github.com/cyberbotics/webots/pull/7099)).
    - Fixed the streaming server refusing `.w3d`, `.wasm`, `.data` and `.json` files under `robot_windows/` ([#7099](https://github.com/cyberbotics/webots/pull/7099)).
    - Fixed the HTTP server of Webots serving files located outside of the robot window, Webots and project directories when the URL of the request contains `..` ([#7099](https://github.com/cyberbotics/webots/pull/7099)).
    - Fixed the `webots-controller` launcher ending with 0 on Windows whatever the controller ended with, and when the controller could not be started ([#7099](https://github.com/cyberbotics/webots/pull/7099)).
    - Fixed building the web renderer (`wrenjs`) with emscripten on Windows, and with a recent emscripten anywhere, whose renderer the web viewer could not call ([#7102](https://github.com/cyberbotics/webots/pull/7102)).
    - Fixed the URDF export (`wb_robot_get_urdf`) using the current joint positions as the zero position of the joints, and misplacing the joints and collision shapes of links having several child links or a joint inside rotated `Pose` nodes, and exporting wrong rotations at a pitch of ±90° ([#7091](https://github.com/cyberbotics/webots/pull/7091)).
    - Fixed devices added to a running robot causing the controller to show the robot window ([#7089](https://github.com/cyberbotics/webots/pull/7089)).
    - Fixed Webots crashing when a supervisor gets, sets, inserts or removes a field value of a node that was removed or regenerated, or at an index another supervisor removed ([#7080](https://github.com/cyberbotics/webots/pull/7080)).
    - Fixed `Lidar.getPointCloud` and `Lidar.getLayerPointCloud` in the Python controller crashing the controller process when no point cloud is available (before the first step or when the point cloud is disabled); they and `Lidar.getRangeImage`, `Lidar.getRangeImageArray` and `Lidar.getLayerRangeImage` now return `None` in that case, and the point cloud methods accept the documented `data_type` argument again ([#7082](https://github.com/cyberbotics/webots/pull/7082)).
    - Fixed `Supervisor.virtualRealityHeadsetGetPosition` and `Supervisor.virtualRealityHeadsetGetOrientation` in the Python controller returning a null pointer instead of the headset position and orientation ([#7081](https://github.com/cyberbotics/webots/pull/7081)).
    - Fixed `Camera.getImageArray` and `Camera.getRecognitionSegmentationImageArray` in the Python controller returning pixels in the wrong order for `image[x][y]` ([#7071](https://github.com/cyberbotics/webots/pull/7071)).
    - Fixed `Lidar` `minRange` changes not taking effect in the range image while the simulation is running ([#7069](https://github.com/cyberbotics/webots/pull/7069)).
    - Fixed stale WREN camera frustums after reading view or projection matrices before culling ([#7043](https://github.com/cyberbotics/webots/pull/7043)).
    - Fixed a bug preventing the `webots-controller` executable from running on arm-based mac devices ([#6806](https://github.com/cyberbotics/webots/pull/6806)).
    - Fixed a typo in the `controller.PositionSensor` Python class: the `motor` property code was calling the wrong method ([#6825](https://github.com/cyberbotics/webots/pull/6825)).
    - Fixed a bug causing Webots to crash when multiple sounds were used with a [Speaker](speaker.md) node ([#6843](https://github.com/cyberbotics/webots/pull/6843)).
    - Fixed a bug causing the "Reload/Reset" buttons in the controller recompilation popup to not work on Windows ([#6844](https://github.com/cyberbotics/webots/pull/6844)).
    - Fixed resolution of relative paths when converting protos to their base nodes ([#6856](https://github.com/cyberbotics/webots/pull/6856)).
      - **As a result of this change, relative paths that are not within a Webots-recognized resource field (ex. `url`) will no longer be updated when a proto is converted to its base nodes.** This should not affect most users.
    - Fixed a bug causing `TrackWheel` nodes to lose their field values when used in a proto converted to a base node ([#6856](https://github.com/cyberbotics/webots/pull/6856)).
    - Fixed a bug causing supervisors to occasionally read stale field values after the simulation was reset ([#6758](https://github.com/cyberbotics/webots/pull/6758)).
    - Fixed a bug causing Webots to occasionally crash when unloading a world ([#6857](https://github.com/cyberbotics/webots/pull/6857)).
    - Fixed a crash occurring when Python was not found on Windows ([#6870](https://github.com/cyberbotics/webots/pull/6870)).
    - Fixed detection of physics plugins in extra projects ([#6880](https://github.com/cyberbotics/webots/pull/6880)).
    - Fixed `addForceWithOffset` and `addTorque` doing the same thing as `addForce` in Python ([#6881](https://github.com/cyberbotics/webots/pull/6881)).
    - Fixed Python controllers on Windows ([#6933](https://github.com/cyberbotics/webots/pull/6933)).
    - OSM importer no longer crashes when run in 3d mode ([#6935](https://github.com/cyberbotics/webots/pull/6935)).
    - Fixed a crash in the OSM importer when a way has multiple layer values ([#7005](https://github.com/cyberbotics/webots/pull/7005)).
    - Fixed Java compilation deprecation warning and run-time warning ([#6936](https://github.com/cyberbotics/webots/pull/6936)).
    - Fixed controller signal handlers not restoring the original handler (e.g. CPython's) on exit ([#6945](https://github.com/cyberbotics/webots/pull/6945)).
    - The viewport now renders correctly on systems with fractional scaling enabled ([#6991](https://github.com/cyberbotics/webots/pull/6991)).
    - USE nodes are now validated before being inserted into the Scene Tree. This fixes some crashes when loading invalid world files ([#6997](https://github.com/cyberbotics/webots/pull/6997)).
    - Fixed a bug causing the "Plain/Wireframe Rendering" and "Follow Object > ..." buttons to incorrectly be shown as unchecked in certain circumstances ([#7000](https://github.com/cyberbotics/webots/pull/7000)).
    - SVG files are now served with the `image/svg+xml` MIME type instead of being rejected as an unsupported file type, so robot windows can use SVG images ([#7007](https://github.com/cyberbotics/webots/pull/7007)).
    - Fixed a crash when entering a quaternion with a negative scalar and a zero vector in the rotation editor ([#7009](https://github.com/cyberbotics/webots/pull/7009)).
    - Fixed textures referenced relative to the world file not loading in web streaming, and PROTO textures not loading when Webots is reached through a path-prefixed proxy ([#7015](https://github.com/cyberbotics/webots/pull/7015)).
    - Fixed a crash in the controller library when removing a node while pose tracking was enabled on another node ([#7023](https://github.com/cyberbotics/webots/pull/7023)).
    - Fixed Default line scale too small for joint axis ([#7025](https://github.com/cyberbotics/webots/pull/7025))
    - Fixed torque feedback on ball joints ([#7028](https://github.com/cyberbotics/webots/pull/7028))
    - Fixed `wb_motor_set_torque` on `BallJoint` motors (assertion failure in debug builds, undefined behavior in release builds), including joints attached to a `Solid` without `physics` ([#7054](https://github.com/cyberbotics/webots/pull/7054)).
    - Fixed `Robot.getDevice` and `Robot.getDeviceByIndex` in the Python controller failing for devices added after the controller started, for example by a Supervisor import ([#7034](https://github.com/cyberbotics/webots/pull/7034)).
    - Fixed a bug preventing Webots from opening its TCP server on macOS 27, where every port was incorrectly reported as already in use ([#7032](https://github.com/cyberbotics/webots/pull/7032)).
    - Fixed duplicate light-intensity scaling in PBR diffuse lighting so it scales linearly with light intensity, with and without shadows ([#7036](https://github.com/cyberbotics/webots/pull/7036)).
      - **Existing scenes tuned around the previous response may need lighting adjustments when using intensities other than 0 or 1.**
    - Fixed false-positive warning about `fieldOfView` modification when updating `projection` of a `Lidar` node ([#7056](https://github.com/cyberbotics/webots/pull/7056)).
    - Controllers now correctly keep track of nodes for which pose tracking is enabled against multiple reference nodes ([#7066](https://github.com/cyberbotics/webots/pull/7066)).
    - Supervisors now correctly apply the sampling period for pose tracking and contact point tracking ([#7066](https://github.com/cyberbotics/webots/pull/7066)).
    - Fixed `Lidar.getLayerRangeImage` and `Lidar.getRangeImageArray` in the Python controller returning the first layer for every layer ([#7070](https://github.com/cyberbotics/webots/pull/7070)).
    - Fixed the joint positions of the Franka Emika `Panda` robot: the initial `position` of joints 4 and 5 did not match the pose of the links, so the joint angles did not follow Franka's kinematic convention ([#7078](https://github.com/cyberbotics/webots/pull/7078)).
      - **The joint 4 and 5 position sensor values of the Panda are now shifted by +0.1708 rad and +1.6 rad respectively: controllers commanding these joints with positions tuned to the previous values need to be updated.**
- Dependency Updates
    - **Windows: switched from the MSYS2 MINGW64 environment to UCRT64. The Webots binaries and the bundled MinGW-w64 compiler are now located in `msys64\ucrt64` instead of `msys64\mingw64` ([#7033](https://github.com/cyberbotics/webots/pull/7033)).**
    - Windows: replaced the custom build of assimp 5.2.3 with the assimp package of MSYS2 ([#7033](https://github.com/cyberbotics/webots/pull/7033)).
    - Added python3-dev (Ubuntu) and python3-devel (Fedora) to the Linux compilation dependencies ([#7141](https://github.com/cyberbotics/webots/pull/7141)).

## Webots R2027b
  
- New Robots, Devices and Objects
    - Added a model of the [OneRobotics A1](https://github.com/katazen/onerobot_h1) 7-DoF robotic arm ([#7022](https://github.com/cyberbotics/webots/pull/7022)).
