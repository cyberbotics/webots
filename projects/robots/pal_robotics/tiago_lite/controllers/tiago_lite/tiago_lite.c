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
 * Description: Simple avoidance controller
 *              The velocity of each wheel is set according to a
 *              Braitenberg-like algorithm which takes the values returned
 *              by the Hokuyo URG-04LX-UG01 as input.
 */

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <webots/camera.h>
#include <webots/device.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/range_finder.h>
#include <webots/robot.h>

#define MAX_SPEED 6.4
#define CRUISING_SPEED 3.0
#define FAR_OBSTACLE_THRESHOLD 0.4
#define NEAR_OBSTACLE_THRESHOLD 0.7
#define FAST_DECREASE_FACTOR 0.9
#define SLOW_DECREASE_FACTOR 0.5
#define UNUSED_POINT 83
#define OMNI_UNUSED_POINT 250
#define N_SECTOR 5

static bool has_device(const char *name) {
  const int n = wb_robot_get_number_of_devices();
  for (int i = 0; i < n; i++) {
    if (strcmp(wb_device_get_name(wb_robot_get_device_by_index(i)), name) == 0)
      return true;
  }
  return false;
}

double check_speed(double speed) {
  if (speed > MAX_SPEED)
    speed = MAX_SPEED;
  return speed;
}

int main(int argc, char **argv) {
  // init webots stuff
  wb_robot_init();

  const int time_step = wb_robot_get_basic_time_step();

  // get devices
  WbDeviceTag urg04lx = wb_robot_get_device("Hokuyo URG-04LX-UG01");

  // the PMB2 base has a left and a right wheel, the OMNI base has two mecanum wheels on each side
  const bool omni_base = has_device("wheel_front_left_joint");
  const int n_wheels = omni_base ? 4 : 2;
  const char *pmb2_wheels[2] = {"wheel_left_joint", "wheel_right_joint"};
  const char *omni_wheels[4] = {"wheel_front_left_joint", "wheel_front_right_joint", "wheel_rear_left_joint",
                                "wheel_rear_right_joint"};
  WbDeviceTag wheels[4];
  for (int i = 0; i < n_wheels; i++)
    wheels[i] = wb_robot_get_device(omni_base ? omni_wheels[i] : pmb2_wheels[i]);

  // enable RGBD camera
  WbDeviceTag rgb_camera = wb_robot_get_device("Astra rgb");
  WbDeviceTag depth_camera = wb_robot_get_device("Astra depth");
  wb_camera_enable(rgb_camera, time_step);
  wb_range_finder_enable(depth_camera, time_step);

  // init urg04lx
  wb_lidar_enable(urg04lx, time_step);
  const int urg04lx_width = wb_lidar_get_horizontal_resolution(urg04lx);  // 667 points

  // defines the sectors
  // On the PMB2 base, the lidar looks forwards: the 180 degrees in front of the robot are used and scanned from left to right.
  // On the OMNI base, the lidar is mounted upside-down on the front right corner of the robot and rotated by -45 degrees:
  // it scans from right to left up to 75 degrees on the left, so only the 150 degrees in front of the robot are used.
  const int first_point = omni_base ? OMNI_UNUSED_POINT : UNUSED_POINT;
  const int last_point = omni_base ? urg04lx_width - 1 : urg04lx_width - UNUSED_POINT - 1;
  const int sector_size = (last_point - first_point) / N_SECTOR;  // 100 points on the PMB2 base

  // defines usefull points (above 5.6m / 2.0 = 2.8m, points not used)
  const float max_range = wb_lidar_get_max_range(urg04lx);
  const double range_threshold = max_range / 2.0;

  // init motors
  for (int i = 0; i < n_wheels; i++) {
    wb_motor_set_position(wheels[i], INFINITY);
    wb_motor_set_velocity(wheels[i], 0.0);
  }

  // control loop
  while (wb_robot_step(time_step) != -1) {
    // get lidar values
    const float *urg04lx_values = wb_lidar_get_range_image(urg04lx);

    // get the obstacles in each sector, from the left to the right of the robot
    double obstacles[N_SECTOR] = {0.0};
    for (int i = first_point; i < first_point + N_SECTOR * sector_size; ++i) {
      if (urg04lx_values[i] < range_threshold) {
        const int sector = (i - first_point) / sector_size;
        obstacles[omni_base ? N_SECTOR - 1 - sector : sector] += (1.0 - urg04lx_values[i] / max_range);
      }
    }
    const double left_obstacle = obstacles[0] / sector_size;
    const double front_left_obstacle = obstacles[1] / sector_size;
    const double front_obstacle = obstacles[2] / sector_size;
    const double front_right_obstacle = obstacles[3] / sector_size;
    const double right_obstacle = obstacles[4] / sector_size;

    // compute the speed according to the information on obstacles
    double left_speed, right_speed;
    if (left_obstacle > right_obstacle && left_obstacle > NEAR_OBSTACLE_THRESHOLD) {
      const double speed_factor = (1.0 - FAST_DECREASE_FACTOR * left_obstacle) * MAX_SPEED / left_obstacle;
      left_speed = check_speed(speed_factor * left_obstacle);
      right_speed = check_speed(speed_factor * right_obstacle);

    } else if (front_left_obstacle > front_right_obstacle && front_left_obstacle > FAR_OBSTACLE_THRESHOLD) {
      const double speed_factor = (1.0 - SLOW_DECREASE_FACTOR * front_left_obstacle) * MAX_SPEED / front_left_obstacle;
      left_speed = check_speed(speed_factor * front_left_obstacle);
      right_speed = check_speed(speed_factor * front_right_obstacle);

    } else if (front_right_obstacle > front_left_obstacle && front_right_obstacle > FAR_OBSTACLE_THRESHOLD) {
      const double speed_factor = (1.0 - SLOW_DECREASE_FACTOR * front_right_obstacle) * MAX_SPEED / front_right_obstacle;
      left_speed = check_speed(speed_factor * front_left_obstacle);
      right_speed = check_speed(speed_factor * front_right_obstacle);

    } else if (right_obstacle > left_obstacle && right_obstacle > NEAR_OBSTACLE_THRESHOLD) {
      const double speed_factor = (1.0 - FAST_DECREASE_FACTOR * right_obstacle) * MAX_SPEED / right_obstacle;
      left_speed = check_speed(speed_factor * left_obstacle);
      right_speed = check_speed(speed_factor * right_obstacle);

    } else if (front_obstacle > NEAR_OBSTACLE_THRESHOLD) {
      const double speed_factor = (1.0 - FAST_DECREASE_FACTOR * front_obstacle) * MAX_SPEED / front_obstacle;
      // more obstacles on the right, so make a left u-turn to avoid being stuck
      if (front_right_obstacle > front_left_obstacle || right_obstacle > left_obstacle) {
        left_speed = -check_speed(speed_factor * front_obstacle);
        right_speed = check_speed(speed_factor * front_obstacle);
      } else {
        left_speed = check_speed(speed_factor * front_obstacle);
        right_speed = -check_speed(speed_factor * front_obstacle);
      }
      wb_robot_step(1);

    } else {
      left_speed = CRUISING_SPEED;
      right_speed = CRUISING_SPEED;
    }

    // set actuators: the wheels are ordered left, right, rear left and rear right
    for (int i = 0; i < n_wheels; i++)
      wb_motor_set_velocity(wheels[i], i % 2 == 0 ? left_speed : right_speed);
  }

  // free(braitenberg_coefficients);
  wb_robot_cleanup();

  return 0;
}
