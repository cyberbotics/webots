/*
 * Copyright 1996-2026 Cyberbotics Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Description: Simple controller to make an "Hello" mouvement with both arms.
 *              It is also possible to move the robot with the keyboard arrows.
 */

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/camera.h>
#include <webots/device.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/range_finder.h>
#include <webots/robot.h>

#define MAX_SPEED 7.0  // [rad/s]
#define N_PARTS 17

static WbDeviceTag robot_parts[N_PARTS];
// PMB2 base: left and right wheels, OMNI base: front left, front right, rear left and rear right mecanum wheels
static WbDeviceTag wheels[4];
static bool omni_base = false;

static bool has_device(const char *name) {
  const int n = wb_robot_get_number_of_devices();
  for (int i = 0; i < n; i++) {
    if (strcmp(wb_device_get_name(wb_robot_get_device_by_index(i)), name) == 0)
      return true;
  }
  return false;
}

static void check_keyboard() {
  double speeds_left = 0.0, speeds_right = 0.0, speeds_strafe = 0.0;

  int key = wb_keyboard_get_key();
  if (key >= 0) {
    switch (key) {
      case WB_KEYBOARD_UP:
        speeds_left = MAX_SPEED;
        speeds_right = MAX_SPEED;
        break;
      case WB_KEYBOARD_DOWN:
        speeds_left = -MAX_SPEED;
        speeds_right = -MAX_SPEED;
        break;
      case WB_KEYBOARD_RIGHT:
        speeds_left = MAX_SPEED;
        speeds_right = -MAX_SPEED;
        break;
      case WB_KEYBOARD_LEFT:
        speeds_left = -MAX_SPEED;
        speeds_right = MAX_SPEED;
        break;
      case WB_KEYBOARD_SHIFT | WB_KEYBOARD_RIGHT:  // strafe to the right
        speeds_strafe = -MAX_SPEED;
        break;
      case WB_KEYBOARD_SHIFT | WB_KEYBOARD_LEFT:  // strafe to the left
        speeds_strafe = MAX_SPEED;
        break;
    }
  }
  if (omni_base) {
    wb_motor_set_velocity(wheels[0], speeds_left - speeds_strafe);
    wb_motor_set_velocity(wheels[1], speeds_right + speeds_strafe);
    wb_motor_set_velocity(wheels[2], speeds_left + speeds_strafe);
    wb_motor_set_velocity(wheels[3], speeds_right - speeds_strafe);
  } else {
    wb_motor_set_velocity(wheels[0], speeds_left);
    wb_motor_set_velocity(wheels[1], speeds_right);
  }
}

int main(int argc, char **argv) {
  // init webots stuff
  wb_robot_init();

  const int time_step = wb_robot_get_basic_time_step();

  // enable RGBD camera
  WbDeviceTag rgb_camera = wb_robot_get_device("Astra rgb");
  wb_camera_enable(rgb_camera, time_step);
  WbDeviceTag depth_camera = wb_robot_get_device("Astra depth");
  wb_range_finder_enable(depth_camera, time_step);

  // get devices
  // initialize the robot's information
  const char *names[N_PARTS] = {"head_2_joint",      "head_1_joint",      "torso_lift_joint",  "arm_right_1_joint",
                                "arm_right_2_joint", "arm_right_3_joint", "arm_right_4_joint", "arm_right_5_joint",
                                "arm_right_6_joint", "arm_right_7_joint", "arm_left_1_joint",  "arm_left_2_joint",
                                "arm_left_3_joint",  "arm_left_4_joint",  "arm_left_5_joint",  "arm_left_6_joint",
                                "arm_left_7_joint"};

  const double target_pos[N_PARTS] = {0.24, -0.67, 0.09,  -0.43, -0.77, 0.00, 0.96, 1.41, 1.2,
                                      0.00, 0.74,  -0.95, 0.06,  1.12,  1.45, 0.00, 0.00};

  // configures and achieves the robot's position desired
  for (int i = 0; i < N_PARTS; i++) {
    robot_parts[i] = wb_robot_get_device(names[i]);
    wb_motor_set_velocity(robot_parts[i], wb_motor_get_max_velocity(robot_parts[i]) / 2.0);
    wb_motor_set_position(robot_parts[i], target_pos[i]);
  }

  // get the wheels: the PMB2 base has two wheels and the OMNI base has four mecanum wheels
  omni_base = has_device("wheel_front_left_joint");
  const char *pmb2_wheels[2] = {"wheel_left_joint", "wheel_right_joint"};
  const char *omni_wheels[4] = {"wheel_front_left_joint", "wheel_front_right_joint", "wheel_rear_left_joint",
                                "wheel_rear_right_joint"};
  for (int i = 0; i < (omni_base ? 4 : 2); i++) {
    wheels[i] = wb_robot_get_device(omni_base ? omni_wheels[i] : pmb2_wheels[i]);
    wb_motor_set_position(wheels[i], INFINITY);
    wb_motor_set_velocity(wheels[i], 0.0);
  }

  // print user instructions
  printf("You can drive this robot by selecting the 3D window and pressing the keyboard arrows.\n");
  if (omni_base)
    printf("Hold the Shift key while pressing the left or right arrow to strafe.\n");

  // enable keyboard and start forward motion
  wb_keyboard_enable(time_step);

  const double initialTime = wb_robot_get_time();

  while (wb_robot_step(time_step) != -1) {
    check_keyboard();

    // Hello mouvement
    const double time = wb_robot_get_time() - initialTime;
    wb_motor_set_position(robot_parts[6], 0.4 * sin(2.0 * time) + 1.17);   // arm_right_4_joint
    wb_motor_set_position(robot_parts[8], 0.3 * sin(5.0 * time));          // arm_right_6_joint
    wb_motor_set_position(robot_parts[13], 0.4 * sin(2.0 * time) + 1.17);  // arm_left_4_joint
    wb_motor_set_position(robot_parts[15], 0.3 * sin(5.0 * time));         // arm_left_6_joint
  };

  wb_robot_cleanup();
  return 0;
}
