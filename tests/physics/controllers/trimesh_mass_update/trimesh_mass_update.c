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

// The mass properties of an IndexedFaceSet computed after the load should be the same as the ones of the equivalent Box.

#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 8

#define POSE_START "Pose { translation 0.1 0.3 0.2 rotation 0 1 0 0.5 children [ "
#define MESH_GEOMETRY                                                                            \
  "IndexedFaceSet { coord Coordinate { point [ -0.2 -0.1 -0.05, 0.2 -0.1 -0.05, 0.2 0.1 -0.05, " \
  "-0.2 0.1 -0.05, -0.2 -0.1 0.05, 0.2 -0.1 0.05, 0.2 0.1 0.05, -0.2 0.1 0.05 ] } "              \
  "coordIndex [ 0 3 2 1 -1 4 5 6 7 -1 0 1 5 4 -1 1 2 6 5 -1 2 3 7 6 -1 3 0 4 7 -1 ] }"
#define BOX_GEOMETRY "Box { size 0.4 0.2 0.1 }"

static WbNodeRef get_node(const char *def) {
  WbNodeRef node = wb_supervisor_node_get_from_def(def);
  ts_assert_pointer_not_null(node, "Node '%s' not found.", def);
  return node;
}

static void compare(const char *mesh_def, const char *box_def) {
  WbNodeRef solids[2] = {get_node(mesh_def), get_node(box_def)};
  double com[2][3], omega[2][3];
  for (int i = 0; i < 2; ++i) {
    const double *position = wb_supervisor_node_get_position(solids[i]);
    const double *center = wb_supervisor_node_get_center_of_mass(solids[i]);
    for (int j = 0; j < 3; ++j)
      com[i][j] = center[j] - position[j];
  }
  ts_assert_vec3_in_delta(com[0][0], com[0][1], com[0][2], com[1][0], com[1][1], com[1][2], 1e-6,
                          "Wrong center of mass for '%s': (%g, %g, %g) instead of (%g, %g, %g).", mesh_def, com[0][0],
                          com[0][1], com[0][2], com[1][0], com[1][1], com[1][2]);

  // the angular velocity resulting from a torque depends on the inertia matrix
  const double torque[3] = {0.1, 0.2, 0.3};
  for (int i = 0; i < 2; ++i)
    wb_supervisor_node_add_torque(solids[i], torque, false);
  wb_robot_step(TIME_STEP);
  for (int i = 0; i < 2; ++i) {
    const double *velocity = wb_supervisor_node_get_velocity(solids[i]);
    for (int j = 0; j < 3; ++j)
      omega[i][j] = velocity[j + 3];
  }
  ts_assert_double_is_bigger(omega[1][0] * omega[1][0] + omega[1][1] * omega[1][1] + omega[1][2] * omega[1][2], 1e-4,
                             "The torque did not rotate '%s'.", box_def);
  ts_assert_vec3_in_delta(omega[0][0], omega[0][1], omega[0][2], omega[1][0], omega[1][1], omega[1][2], 1e-6,
                          "Wrong inertia matrix for '%s': angular velocity is (%g, %g, %g) instead of (%g, %g, %g).", mesh_def,
                          omega[0][0], omega[0][1], omega[0][2], omega[1][0], omega[1][1], omega[1][2]);
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  wb_robot_step(TIME_STEP);

  // add a bounding object to a solid which had none
  wb_supervisor_field_import_sf_node_from_string(wb_supervisor_node_get_field(get_node("MESH_IMPORT"), "boundingObject"),
                                                 POSE_START MESH_GEOMETRY " ] }");
  wb_supervisor_field_import_sf_node_from_string(wb_supervisor_node_get_field(get_node("BOX_IMPORT"), "boundingObject"),
                                                 POSE_START BOX_GEOMETRY " ] }");

  // move the geometry inside the bounding object
  const double translation[3] = {-0.2, 0.1, 0.4};
  wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(get_node("MESH_MOVE_POSE"), "translation"), translation);
  wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(get_node("BOX_MOVE_POSE"), "translation"), translation);

  // double the size of the geometry along the x-axis
  WbFieldRef point = wb_supervisor_node_get_field(get_node("MESH_RESIZE_COORD"), "point");
  for (int i = 0; i < 8; ++i) {
    const double *p = wb_supervisor_field_get_mf_vec3f(point, i);
    const double new_point[3] = {2.0 * p[0], p[1], p[2]};
    wb_supervisor_field_set_mf_vec3f(point, i, new_point);
  }
  const double size[3] = {0.8, 0.2, 0.1};
  wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(get_node("BOX_RESIZE_GEOMETRY"), "size"), size);

  wb_robot_step(TIME_STEP);

  compare("MESH_IMPORT", "BOX_IMPORT");
  compare("MESH_MOVE", "BOX_MOVE");
  compare("MESH_RESIZE", "BOX_RESIZE");

  ts_send_success();
  return EXIT_SUCCESS;
}
