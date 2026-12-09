// Copyright 1996-2026 Cyberbotics Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <math.h>
#include <stdio.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/supervisor.h>
#include "../../../lib/ts_assertion.h"

#define TIME_STEP 16
#define STEP_SECONDS (TIME_STEP * 0.001)
#define FORCE_STEPS 24
#define MOTION_STEPS 28
#define TRAVEL_TOLERANCE 0.01

// Uphill unit vector for the 30-degree incline.
static const double uphill[3] = {0.8660254037844386, 0.0, 0.5};

typedef struct {
  double plain_distance;
  double track_distance;
  double belt_speed;
  double peak_belt_speed;
} UphillTrial;

static double uphill_position(WbNodeRef load) {
  const double *position = wb_supervisor_node_get_position(load);
  return position[0] * uphill[0] + position[2] * uphill[2];
}

static UphillTrial push_loads(WbNodeRef plain_load, WbNodeRef track_load, WbDeviceTag sensor) {
  wb_supervisor_node_load_state(plain_load, "__init__");
  wb_supervisor_node_load_state(track_load, "__init__");
  const double initial_plain = uphill_position(plain_load);
  const double initial_track = uphill_position(track_load);
  const double initial_belt = wb_position_sensor_get_value(sensor);
  double previous_belt = initial_belt;
  double peak_belt_speed = 0.0;
  // For a 1 kg load, gravity plus Coulomb friction resists uphill motion by about 11.7 N.
  const double force[3] = {20.0 * uphill[0], 0.0, 20.0 * uphill[2]};
  for (int i = 0; i < FORCE_STEPS; ++i) {
    wb_supervisor_node_add_force(plain_load, force, false);
    wb_supervisor_node_add_force(track_load, force, false);
    wb_robot_step(TIME_STEP);
    const double belt_position = wb_position_sensor_get_value(sensor);
    peak_belt_speed = fmax(peak_belt_speed, fabs(belt_position - previous_belt) / STEP_SECONDS);
    previous_belt = belt_position;
  }

  const UphillTrial result = {uphill_position(plain_load) - initial_plain, uphill_position(track_load) - initial_track,
                              (previous_belt - initial_belt) / (FORCE_STEPS * STEP_SECONDS), peak_belt_speed};
  return result;
}

static double run_moving_belt(WbNodeRef track_load, WbDeviceTag belt, WbDeviceTag sensor, double speed) {
  wb_supervisor_node_load_state(track_load, "__init__");
  const double initial_track = uphill_position(track_load);
  const double initial_belt = wb_position_sensor_get_value(sensor);
  wb_motor_set_position(belt, INFINITY);
  wb_motor_set_velocity(belt, speed);
  for (int i = 0; i < MOTION_STEPS; ++i)
    wb_robot_step(TIME_STEP);
  const double distance = uphill_position(track_load) - initial_track;
  const double mean_speed = (wb_position_sensor_get_value(sensor) - initial_belt) / (MOTION_STEPS * STEP_SECONDS);
  printf("Moving belt: mean speed %.9g m/s, load travel %.9g m\n", mean_speed, distance);
  ts_assert_double_in_delta(mean_speed, speed, 1e-6, "The moving belt must reach %g m/s (got %g m/s).", speed, mean_speed);
  return distance;
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  const WbDeviceTag belt = wb_robot_get_device("belt");
  const WbDeviceTag sensor = wb_robot_get_device("belt position");
  wb_position_sensor_enable(sensor, TIME_STEP);
  wb_motor_set_position(belt, INFINITY);
  wb_motor_set_velocity(belt, 0.0);

  const WbNodeRef plain_load = wb_supervisor_node_get_from_def("PLAIN_LOAD");
  const WbNodeRef track_load = wb_supervisor_node_get_from_def("TRACK_LOAD");
  wb_robot_step(TIME_STEP);

  const UphillTrial stopped = push_loads(plain_load, track_load, sensor);
  // Give the position controller a small error so it runs below the speed cap.
  wb_motor_set_velocity(belt, 0.5);
  wb_motor_set_position(belt, wb_position_sensor_get_value(sensor) + 1e-8);
  const UphillTrial near_zero = push_loads(plain_load, track_load, sensor);
  printf("Stopped belt: mean speed %.9g m/s, plain travel %.9g m, track travel %.9g m\n", stopped.belt_speed,
         stopped.plain_distance, stopped.track_distance);
  printf("Position-controlled belt: mean speed %.9g m/s, peak speed %.9g m/s, plain travel %.9g m, track travel %.9g m\n",
         near_zero.belt_speed, near_zero.peak_belt_speed, near_zero.plain_distance, near_zero.track_distance);
  const double forward = run_moving_belt(track_load, belt, sensor, 0.5);
  const double reverse = run_moving_belt(track_load, belt, sensor, -0.5);
  fflush(stdout);

  ts_assert_double_equal(stopped.peak_belt_speed, 0.0, "The stationary belt must remain stopped.");
  ts_assert_boolean_equal(near_zero.belt_speed > 0.0 && near_zero.peak_belt_speed < 1e-6,
                          "Position control must produce a small nonzero belt speed (mean: %g m/s, peak: %g m/s).",
                          near_zero.belt_speed, near_zero.peak_belt_speed);
  ts_assert_boolean_equal(stopped.plain_distance > 0.3 && near_zero.plain_distance > 0.3,
                          "The reference load must move uphill (got %g and %g m).", stopped.plain_distance,
                          near_zero.plain_distance);
  ts_assert_double_in_delta(stopped.track_distance, stopped.plain_distance, TRAVEL_TOLERANCE,
                            "The stationary Track must match the plain incline (track: %g m, plain: %g m).",
                            stopped.track_distance, stopped.plain_distance);
  ts_assert_double_in_delta(near_zero.track_distance, near_zero.plain_distance, TRAVEL_TOLERANCE,
                            "The near-zero speed Track must match the plain incline (track: %g m, plain: %g m).",
                            near_zero.track_distance, near_zero.plain_distance);
  ts_assert_boolean_equal(forward > 0.05 && reverse < -0.05,
                          "The moving belt must carry the load uphill and downhill (got %g and %g m).", forward, reverse);

  ts_send_success();
  return 0;
}
