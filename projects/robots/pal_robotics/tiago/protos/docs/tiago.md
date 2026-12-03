Designed by PAL Robotics, TIAGo is a two-wheeled human-like robot with a torso, a head and one articulated arm finished by a parallel gripper as end-effector.
It is completely ROS based, fully customizable and expandable with extra sensors and devices like other end-effector (Hey5 hand).

More information on the TIAGo robot can be found on their [website](https://pal-robotics.com/robot/tiago/) or in the [technical specifications datasheet](https://pal-robotics.com/datasheet/tiago/).

### Tiago PROTO

Derived from [Robot](https://cyberbotics.com/doc/reference/robot).

```
Tiago {
  SFVec3f     translation      0 0 0.095
  SFRotation  rotation         0 0 1 0
  SFString    name             "TIAGo"
  SFString    controller       "tiago"
  MFString    controllerArgs   []
  SFString    window           "<generic>"
  SFString    customData       ""
  SFBool      supervisor       FALSE
  SFBool      synchronization  TRUE
  SFBool      selfCollision    FALSE
  SFString    base             "PMB2"
  SFNode      endEffectorSlot  TiagoGripper {}
  MFNode      cameraSlot       Astra { translation -0.028 -0.035 -0.009 rotation 1 0 0 -1.5708}
  MFNode      lidarSlot        HokuyoUrg04lxug01 {}
}
```

#### Tiago Field Summary

- `base`: Defines the mobile base of the robot: the two-wheeled `TiagoPmb2Base` ("PMB2") or the omnidirectional `TiagoOmniBase` ("OMNI").
With the OMNI base, the robot stands on the floor at a height of 0.0762 instead of 0.095 and the world needs the [ContactProperties](https://cyberbotics.com/doc/reference/contactproperties) of the mecanum wheels described in the documentation of the `TiagoOmniBase`.
The default controller drives the two wheels of the PMB2 base as well as the four mecanum wheels of the OMNI base.
- `endEffectorSlot`:  Defines the robot end effector.
- `cameraSlot`:  Extends the robot with a camera at head level.
- `lidarSlot`: Extends the robot with a lidar.
With the OMNI base, this lidar replaces the front lidar of the base: it is mounted upside-down on its front right corner.

### Sample

You will find the following samples in this folder: "[WEBOTS\_HOME/projects/robots/pal\_robotics/tiago/worlds]({{ url.github_tree }}/projects/robots/pal_robotics/tiago/worlds)".

#### [tiago.wbt]({{ url.github_tree }}/projects/robots/pal_robotics/tiago/worlds/tiago.wbt)

![tiago.wbt.png](images/tiago/tiago.wbt.thumbnail.jpg) This simulation shows a TIAGo making hello in an industrial environment.
It can also been controlled using the keyboard arrows.

#### [tiago\_omni.wbt]({{ url.github_tree }}/projects/robots/pal_robotics/tiago/worlds/tiago\_omni.wbt)

![tiago\_omni.wbt.png](images/tiago/tiago_omni.wbt.thumbnail.jpg) This simulation shows a TIAGo mounted on the OMNI base making hello in an industrial environment.
It can also be controlled using the keyboard arrows: with the Shift key, the left and right arrows make it strafe.

#### [tiago\_hey5\_hand.wbt]({{ url.github_tree }}/projects/robots/pal_robotics/tiago/worlds/tiago\_hey5\_hand.wbt)

![tiago\_hey5\_hand.wbt.png](images/tiago/tiago_hey5_hand.wbt.thumbnail.jpg) This simulation shows a TIAGo with Hey5 hand making hello with the sign "Peace" with these fingers in an industrial environment.
It can also be controlled using the arrows on the keyboard.
