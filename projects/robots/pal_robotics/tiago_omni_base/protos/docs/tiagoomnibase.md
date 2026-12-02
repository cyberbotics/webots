Designed by PAL Robotics, TIAGo OMNI Base is a mecanum omnidirectional robot.
The model is a modular mobile platform that automates deliveries in industrial environment.
It is completely ROS based and customizable with accessories to adapt to any specific need.

More information on the TIAGo OMNI Base robot can be found on their [website](https://pal-robotics.com/robot/tiago-omni-base/) or in the [technical specifications datasheet](https://pal-robotics.com/datasheet/tiago-omni-base/).

### TiagoOmniBase PROTO

Derived from [Robot](https://cyberbotics.com/doc/reference/robot).

```
TiagoOmniBase {
  SFVec3f      translation      0 0 0.0762
  SFRotation   rotation         0 0 1 0
  SFString     name             "TIAGo OMNI Base"
  SFString     controller       "tiago_omni_base"
  MFString     controllerArgs   []
  SFString     window          "<generic>"
  SFString     customData       ""
  SFBool       supervisor       FALSE
  SFBool       synchronization  TRUE
  SFBool       selfCollision    FALSE
  SFString     model            "PAL Robotics - TIAGo OMNI Base"
  MFNode       bodySlot         []
  MFNode       lidarSlot        TiagoOmniBaseLidar {}
}
```

> **Note:** For the mecanum wheels to behave correctly and not to sink into the floor under the weight of the robot, the following [ContactProperties](https://cyberbotics.com/doc/reference/contactproperties) should be added in the `contactProperties` field of the [WorldInfo](https://cyberbotics.com/doc/reference/worldinfo) node:

```
  contactProperties [
    ContactProperties {
      material1 "TIAGo OMNI front right and rear left wheel material"
      coulombFriction [
        0, 2, 0
      ]
      frictionRotation -0.785398 0
      bounce 0
      forceDependentSlip [
        10, 0
      ]
      softCFM 0.0001
    }
    ContactProperties {
      material1 "TIAGo OMNI front left and rear right wheel material"
      coulombFriction [
        0, 2, 0
      ]
      frictionRotation 0.785398 0
      bounce 0
      forceDependentSlip [
        10, 0
      ]
      softCFM 0.0001
    }
  ]
```

#### TiagoOmniBase Field Summary

- `bodySlot`:  Extends the robot with new nodes (such as the `TiagoBody` for example).
- `lidarSlot`: Defines the front lidar of the robot, which is mounted upside-down on its front right corner.
The default one is the same SICK lidar as the rear lidar of the robot and is named "base\_front\_laser".

### Sample

You will find the following sample in this folder: "[WEBOTS\_HOME/projects/robots/pal\_robotics/tiago\_omni\_base/worlds]({{ url.github_tree }}/projects/robots/pal_robotics/tiago_omni_base/worlds)".

#### [tiago\_omni\_base.wbt]({{ url.github_tree }}/projects/robots/pal_robotics/tiago_omni_base/worlds/tiago\_omni\_base.wbt)

![tiago_omni_base.wbt.png](images/tiago_omni_base/tiago_omni_base.wbt.thumbnail.jpg) This simulation shows a TIAGo OMNI Base moving in an industrial environment: it strafes around the obstacles detected by its two lidars and turns on the spot when it cannot.
