# Version R2027a Released

<p id="publish-data">By Olivier Michel - 3rd December 2026</p>
<!--  -->
---

It has been almost two years since the last release, and today we are happy to announce Webots R2027a!
This new version brings a new mobile manipulator, a Blender-style navigation in the 3D view, a lower memory footprint, a much more complete URDF export and a long list of bug fixes.

Here we are going to present some of the main new features, but for a comprehensive list of changes please refer to the [Change Log](../reference/changelog-r2027.md).

## New Robots

Three new robot models have been added to the Webots library.
The P3Bot from the [Robolab](https://robolab.unex.es/) research group is a mobile manipulation platform with a four-wheel omnidirectional base, two robotic arms, a 360° vision system, a depth camera, a 3D lidar and an IMU.
Its arms are [Kinova Gen3](https://www.kinovarobotics.com/product/gen3-robot) manipulators with 7 degrees of freedom and a two-finger gripper, which are also available as a separate model to mount on your own robots.

%figure "P3Bot"
![P3Bot](images/p3bot.thumbnail.jpg)
%end

You can discover these new models in the `base.wbt` and `tables.wbt` demo worlds under `File > Open Sample World`.

The third one is the TIAGo OMNI Base from [PAL Robotics](https://pal-robotics.com/robot/tiago-omni-base/), a mobile platform with four mecanum wheels that can move in any direction.
You can try it on its own in the `tiago_omni_base.wbt` world, or carrying a TIAGo in `tiago_omni.wbt`: the `Tiago`, `TiagoLite` and `Tiago++` robots have a new `base` field to mount them on it.

Existing models were improved too: the Franka Emika Panda has a new `baseSlot` field and joint position limits aligned with Franka's specifications, and the KHR-3HV has proper `Accelerometer` and `Gyro` nodes.

---

## Blender-style Navigation

If you come from Blender, FreeCAD or a similar 3D application, you can now navigate in the 3D view the way you are used to.
Set the new **Mouse mode** preference to **Blender** in `Tools > Preferences > General`, and the middle mouse button drives the camera: drag to orbit, <kbd>Shift</kbd> + drag to pan and <kbd>Ctrl</kbd> + drag to zoom.

The default mode is unchanged, so nothing moves unless you opt in.
See the [3D window documentation](../guide/the-3d-window.md) for the details.

---

## Lower Memory Footprint

Webots now needs less memory to load a world and to keep its meshes.
The data for the optional rendering of mesh normals is no longer built for every mesh, identical vertices are uploaded to the GPU only once, and the copy of the mesh data kept in main memory is freed after the upload.

---

## A More Complete URDF Export

The URDF description returned by `wb_robot_get_urdf` now includes the mass, center of mass and inertia matrix of every [Solid](../reference/solid.md) node that has a [Physics](../reference/physics.md) node.

The export was also corrected in many places.
Joints are exported at their zero position instead of their current position, links with several child links get correctly placed joints and collision shapes, a geometry set directly as `boundingObject` is no longer ignored, and capsules and tilted cameras get the right orientation.

---

## PROTO and World Files

- A `Transform` node with the default scale is no longer converted to a `Pose` node in files whose header declares Webots R2027a or later, so that you can use a non-scaling `Transform` on purpose.
Older files are still converted when they are loaded, as explained in the [upgrade guide](../guide/from-2023a-to-2023b.md).
- `EXTERNPROTO` declarations accept the new `home://` scheme for paths relative to the HOME directory of the user, and Webots preserves them when it saves a world.
- Procedural PROTO files can read environment variables with the new `wbenv` JavaScript module, documented in the [reference manual](../reference/javascript-procedural-proto.md).

---

## Python Controllers

Many bugs of the Python API were fixed in this release.
`Lidar.getPointCloud` and `Lidar.getLayerPointCloud` no longer crash the controller when no point cloud is available, and return `None` instead.
`Lidar.getLayerRangeImage` and `Lidar.getRangeImageArray` return the right layer, `Robot.getDevice` finds the devices added after the controller started, and `addForceWithOffset` and `addTorque` do what their names say.

One fix changes the result of existing code: `Camera.getImageArray` and `Camera.getRecognitionSegmentationImageArray` now return the pixels in the documented `image[x][y]` order.
If your controller compensated for the previous order, you will have to adapt it.

---

## Web Streaming and Robot Windows

The HTTP server embedded in Webots received several fixes.
It no longer answers a request with a previously requested file when a client sends several requests on the same connection, which could leave the web viewer or a robot window partially loaded.
It no longer serves files located outside of the robot window, Webots and project directories when the URL of a request contains `..`.
Robot windows can now use SVG images, and textures referenced relative to the world file are displayed in the web viewer.

---

## Windows

**Webots for Windows is now built with the UCRT64 environment of MSYS2 instead of MINGW64.**
The Webots binaries and the bundled MinGW-w64 compiler are located in `msys64\ucrt64` instead of `msys64\mingw64`, so you may have to update the paths used by your scripts.

The `libController.a` and `libCppController.a` libraries were removed.
Please link your controllers with `Controller.lib` and `CppController.lib` instead.

---

## Before You Upgrade

A few changes may affect your existing simulations:

- The diffuse lighting of PBR materials now scales linearly with the intensity of the lights.
Scenes that use light intensities other than 0 or 1 may need some lighting adjustments.
- The position sensor values of joints 4 and 5 of the Panda robot are shifted by +0.1708 rad and +1.6 rad respectively, to follow Franka's kinematic convention.
Controllers that command these joints with positions tuned to the previous values need to be updated.
- When a PROTO is converted to its base nodes, relative paths that are not in a resource field such as `url` are no longer updated.
- The `TiagoBase` PROTO was renamed to `TiagoPmb2Base` and its `tiago_base` controller to `tiago_pmb2_base`.
A deprecated `TiagoBase` PROTO still loads existing worlds, but it comes without a default controller.

---

## Extra Goodies

Webots is now compatible with Ubuntu 26.04 "Resolute Raccoon".
The [Docker images](https://hub.docker.com/r/cyberbotics/webots) of Webots are now built on Ubuntu 26.04 as well.

**Go and [download Webots R2027a](https://cyberbotics.com/#download) today, so you do not miss out on all these great new features!**

---

## Acknowledgements

The current release includes contributions from [aliouswe](https://github.com/alectimison-maker), [Alper](https://github.com/Albaryan), [Anthony Welte](https://github.com/TonyWelte), [Anton Kesy](https://github.com/antonkesy), [Artem P](https://github.com/futuristicmushroom777), [Benjamin Délèze](https://github.com/BenjaminDeleze), [Carlos Alvarado Martinez](https://github.com/calvarado2004), [Chi-Wei Lee](https://github.com/Arthur031221), [CR3](https://github.com/CR3op), [Darko Lukić](https://github.com/lukicdarkoo), [Freed GB](https://github.com/FreedGB), [G Dutton](https://github.com/gdttn), [Gaël Écorchard](https://github.com/galou), [Haidar Saad](https://github.com/haidar996), [harunkurtdev](https://github.com/harunkurtdev), [Ismet Vahidezade](https://github.com/ismetvahidzade986-sketch), [Jo Carllyle](https://github.com/calyle), [John Michael Burke](https://github.com/johnmichael-burke), [Kolja](https://github.com/razzeee), [Krishna Mahajan](https://github.com/kris072008), [Lim Jooyoung](https://github.com/mmporong), [Martin Packbier](https://github.com/packbier), [Olivier Michel](https://github.com/omichel), [Paneendra Kumar](https://github.com/paneendrakumar0), [peachtree0222](https://github.com/peachtree0222), [Pylgos](https://github.com/Pylgos), Rin Katsuragi, [Rohit Singh](https://github.com/Rohit-Singh-01), [Ryan DeBarger](https://github.com/ryan-deb), [sean85914](https://github.com/sean85914), [Sergio Eslava](https://github.com/SergioEslava), [Shaik Khaja Baba](https://github.com/baba2712), [ShuffleWire](https://github.com/ShuffleWire), [Stanley Zhao](https://github.com/RamessesN), [Stefania Pedrazzi](https://github.com/stefaniapedrazzi), [trbljump](https://github.com/trbljump), [Yann](https://github.com/Yann-D-N7), [Yousef](https://github.com/yosefther), [yunyv](https://github.com/yunyv), [yurekami](https://github.com/yurekami), [Zaid](https://github.com/nottzaid), and [Zhewen Tan](https://github.com/tandede).

Special thanks go to these contributors and the many other members of our community who have contributed by reporting issues, bugs or provided support and moderation in our [Discord](https://discord.com/invite/nTWbN9m) channel.
