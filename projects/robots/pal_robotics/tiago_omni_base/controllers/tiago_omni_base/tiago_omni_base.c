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
 * Description: Simple obstacle avoidance controller using the omnidirectional wheels.
 *              The robot moves forwards. When its two lidars detect an obstacle on its way, it strafes around it on the
 *              side where there is more room. When it cannot strafe any further or when the obstacle is too wide, it turns
 *              on the spot until the way is free.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <webots/device.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/nodes.h>
#include <webots/robot.h>

#define SPEED 4.0             // speed of the wheels [rad/s]
#define HALF_LENGTH 0.3585    // half of the length of the robot [m]
#define HALF_WIDTH 0.2485     // half of the width of the robot [m]
#define TURNING_RADIUS 0.44   // radius of the circle swept by the corners of the robot when it turns on the spot [m]
#define MARGIN 0.35           // room to keep between the robot and the obstacles it passes [m]
#define BLOCKED_DISTANCE 0.8  // the way is blocked when an obstacle is closer than this distance in front of the robot [m]
#define FREE_DISTANCE 1.2     // the way is free again when no obstacle is closer than this distance in front of the robot [m]
#define SIDE_DISTANCE 0.6     // the robot keeps away from the obstacles closer than this distance on its sides [m]
#define NOISE 0.3             // two neighbour rays hitting the same obstacle measure distances closer than this value [m]
#define STRAFING_TIME 5.0     // the robot stops strafing along an obstacle and turns after this time [s]

enum { FRONT, LEFT, REAR, RIGHT, AROUND, N_CLEARANCES };

// wheels in this order: front left, front right, rear left, rear right
static WbDeviceTag wheels[4];

// Moves the robot forwards, to the left and counterclockwise at the same time, the speeds are expressed in rad/s at the wheels.
static void base_move(double forwards, double left, double counterclockwise) {
  const double speeds[4] = {forwards - left - counterclockwise, forwards + left + counterclockwise,
                            forwards + left - counterclockwise, forwards - left + counterclockwise};
  for (int i = 0; i < 4; i++)
    wb_motor_set_velocity(wheels[i], speeds[i]);
}

static WbDeviceTag get_lidar(const char *name, int time_step) {
  const WbDeviceTag lidar = wb_robot_get_device(name);
  if (lidar == 0 || wb_device_get_node_type(lidar) != WB_NODE_LIDAR) {
    fprintf(stderr, "This controller needs the two lidars of the robot, but the \"%s\" lidar is missing.\n", name);
    wb_robot_cleanup();
    exit(EXIT_FAILURE);
  }
  wb_lidar_enable(lidar, time_step);
  return lidar;
}

// Updates the room left in front of the robot, on its sides, behind it and to turn on the spot with the points measured by a
// lidar located at the position (x, y) of the robot frame and oriented along the yaw angle.
static void measure_clearance(WbDeviceTag lidar, double x, double y, double yaw, double clearance[N_CLEARANCES]) {
  const float *ranges = wb_lidar_get_range_image(lidar);
  const int n = wb_lidar_get_horizontal_resolution(lidar);
  const double fov = wb_lidar_get_fov(lidar);
  for (int i = 0; i < n; i++) {
    if (isinf(ranges[i]))  // no obstacle within the range of the lidar
      continue;
    // skip the isolated points: the distance measured by a single ray hitting the edge of an obstacle is not reliable
    if ((i == 0 || fabs(ranges[i - 1] - ranges[i]) > NOISE) && (i == n - 1 || fabs(ranges[i + 1] - ranges[i]) > NOISE))
      continue;
    // the lidars are mounted upside-down: they scan counterclockwise
    const double angle = yaw + (i - 0.5 * (n - 1)) * fov / n;
    const double px = x + ranges[i] * cos(angle), py = y + ranges[i] * sin(angle);
    const double dx = fabs(px) - HALF_LENGTH, dy = fabs(py) - HALF_WIDTH;
    if (dx > 0.0 && dy < MARGIN) {  // on the way of the robot when it moves forwards or backwards
      const int direction = px > 0.0 ? FRONT : REAR;
      clearance[direction] = fmin(clearance[direction], dx);
    }
    if (dy > 0.0 && dx < MARGIN) {  // on the way of the robot when it strafes
      const int direction = py > 0.0 ? LEFT : RIGHT;
      clearance[direction] = fmin(clearance[direction], dy);
    }
    if (dx > 0.0 || dy > 0.0)
      clearance[AROUND] = fmin(clearance[AROUND], sqrt(px * px + py * py) - TURNING_RADIUS);
  }
}

int main(int argc, char **argv) {
  // init webots stuff
  wb_robot_init();

  const int time_step = wb_robot_get_basic_time_step();

  // init motors
  wheels[0] = wb_robot_get_device("wheel_front_left_joint");
  wheels[1] = wb_robot_get_device("wheel_front_right_joint");
  wheels[2] = wb_robot_get_device("wheel_rear_left_joint");
  wheels[3] = wb_robot_get_device("wheel_rear_right_joint");
  for (int i = 0; i < 4; ++i) {
    wb_motor_set_position(wheels[i], INFINITY);
    wb_motor_set_velocity(wheels[i], 0.0);
  }

  // init lidars: the front one is on the front right corner of the robot and the rear one on its rear left corner
  const WbDeviceTag front_lidar = get_lidar("base_front_laser", time_step);
  const WbDeviceTag rear_lidar = get_lidar("base_rear_laser", time_step);

  // init dynamic variables
  int blocked = 0;  // 1 when an obstacle is on the way of the robot, 0 otherwise
  int strafe = 0;   // 1 when strafing to the left, -1 when strafing to the right
  int turn = 0;     // 1 when turning counterclockwise on the spot, -1 when turning clockwise on the spot, 0 otherwise
  double strafing_time = 0.0;  // time spent strafing since the way is blocked [s]

  // control loop
  while (wb_robot_step(time_step) != -1) {
    // get the room left around the robot from the two lidars
    double clearance[N_CLEARANCES] = {INFINITY, INFINITY, INFINITY, INFINITY, INFINITY};
    measure_clearance(front_lidar, 0.27512, -0.18297, -M_PI_4, clearance);
    measure_clearance(rear_lidar, -0.27512, 0.18297, 3.0 * M_PI_4, clearance);

    if (!blocked && clearance[FRONT] < BLOCKED_DISTANCE) {
      // an obstacle is on the way: strafe around it on the side where there is more room
      blocked = 1;
      strafe = clearance[LEFT] > clearance[RIGHT] ? 1 : -1;
      strafing_time = 0.0;
    } else if (blocked && clearance[FRONT] > FREE_DISTANCE) {
      blocked = 0;
      turn = 0;
    }

    if (blocked && turn == 0) {
      const int no_room = clearance[strafe == 1 ? LEFT : RIGHT] < SIDE_DISTANCE;
      if ((no_room || strafing_time > STRAFING_TIME) && clearance[AROUND] > MARGIN)
        // no more room to strafe or the obstacle is too wide: turn on the spot until the way is free, away from the side
        // where there is no room, or otherwise to face the direction in which the robot was strafing
        turn = no_room ? -strafe : strafe;
      else if (no_room)  // no room to turn either: strafe back
        strafe = -strafe;
    }

    if (!blocked) {
      // move forwards, strafing away from the obstacles which are close to a side of the robot
      const double left = fmax(0.0, SIDE_DISTANCE - clearance[RIGHT]) - fmax(0.0, SIDE_DISTANCE - clearance[LEFT]);
      base_move(SPEED, SPEED * left / SIDE_DISTANCE, 0.0);
    } else if (turn != 0)
      base_move(0.0, 0.0, turn * SPEED);
    else if (clearance[strafe == 1 ? LEFT : RIGHT] > SIDE_DISTANCE) {
      base_move(0.0, strafe * SPEED, 0.0);
      strafing_time += time_step / 1000.0;
    } else  // no room to strafe on any side or to turn: move back
      base_move(clearance[REAR] > MARGIN ? -SPEED : 0.0, 0.0, 0.0);
  }

  wb_robot_cleanup();

  return 0;
}
