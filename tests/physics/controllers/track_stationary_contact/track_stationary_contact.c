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
#include <webots/motor.h>
#include <webots/supervisor.h>
#include "../../../lib/ts_assertion.h"

#define TIME_STEP 16

// Uphill unit vector for the 30-degree incline.
static const double uphill[3] = {0.8660254037844386, 0.0, 0.5};

static double uphill_position(WbNodeRef load) {
  const double *position = wb_supervisor_node_get_position(load);
  return position[0] * uphill[0] + position[2] * uphill[2];
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  const WbDeviceTag belt = wb_robot_get_device("belt");
  wb_motor_set_position(belt, INFINITY);
  wb_motor_set_velocity(belt, 0.0);

  const WbNodeRef plain_load = wb_supervisor_node_get_from_def("PLAIN_LOAD");
  const WbNodeRef track_load = wb_supervisor_node_get_from_def("TRACK_LOAD");
  for (int i = 0; i < 25; ++i)
    wb_robot_step(TIME_STEP);

  const double initial_plain = uphill_position(plain_load);
  const double initial_track = uphill_position(track_load);
  const double force[3] = {12.0 * uphill[0], 0.0, 12.0 * uphill[2]};
  for (int i = 0; i < 28; ++i) {
    wb_supervisor_node_add_force(plain_load, force, false);
    wb_supervisor_node_add_force(track_load, force, false);
    wb_robot_step(TIME_STEP);
  }

  const double plain_distance = uphill_position(plain_load) - initial_plain;
  const double track_distance = uphill_position(track_load) - initial_track;
  ts_assert_boolean_equal(plain_distance > 0.02, "The load must move uphill on the reference incline (got %g m).",
                          plain_distance);
  ts_assert_double_in_delta(track_distance, plain_distance, 0.002,
                            "The stationary track must match the plain incline (track: %g m, plain: %g m).", track_distance,
                            plain_distance);
  ts_send_success();
  return 0;
}
