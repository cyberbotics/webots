#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#include <math.h>

#define TIME_STEP 32
#define DELTA 1e-6

static void verify_all_cases(const char *stage) {
  const double expected_box_size[3] = {0.1, 0.1, 0.1};

  // Case 1: Template PROTO with a nested Solid PROTO inside a template-regenerator SFNode parameter.
  WbNodeRef case1 = wb_supervisor_node_get_from_def("CASE1");
  ts_assert_pointer_not_null(case1, "%s: CASE1 node not found.", stage);

  WbFieldRef nested_child_field = wb_supervisor_node_get_field(case1, "nestedChild");
  ts_assert_pointer_not_null(nested_child_field, "%s: CASE1 nestedChild field not found.", stage);
  WbNodeRef case1_child = wb_supervisor_field_get_sf_node(nested_child_field);
  ts_assert_pointer_not_null(case1_child, "%s: CASE1 nestedChild node not found.", stage);

  const double expected_case1_t[3] = {0.25, 0.35, 0.45};
  const double expected_case1_r[4] = {0.0, 1.0, 0.0, 0.75};
  const double c1 = cos(0.75);
  const double s1 = sin(0.75);
  const double expected_case1_m[9] = {c1, 0.0, s1, 0.0, 1.0, 0.0, -s1, 0.0, c1};

  const double *case1_t = wb_supervisor_field_get_sf_vec3f(wb_supervisor_node_get_field(case1_child, "translation"));
  ts_assert_doubles_in_delta(3, case1_t, expected_case1_t, DELTA, "%s: CASE1 child translation mismatch.", stage);

  const double *case1_r = wb_supervisor_field_get_sf_rotation(wb_supervisor_node_get_field(case1_child, "rotation"));
  ts_assert_doubles_in_delta(4, case1_r, expected_case1_r, DELTA, "%s: CASE1 child rotation mismatch.", stage);

  WbNodeRef nested_solid = wb_supervisor_node_get_from_proto_def(case1_child, "NESTED_CHILD_SOLID");
  ts_assert_pointer_not_null(nested_solid, "%s: NESTED_CHILD_SOLID not found.", stage);
  ts_assert_doubles_in_delta(3, wb_supervisor_node_get_position(nested_solid), expected_case1_t, DELTA,
                             "%s: NESTED_CHILD_SOLID position mismatch.", stage);
  ts_assert_doubles_in_delta(9, wb_supervisor_node_get_orientation(nested_solid), expected_case1_m, DELTA,
                             "%s: NESTED_CHILD_SOLID orientation mismatch.", stage);

  WbNodeRef case1_box = wb_supervisor_node_get_from_proto_def(case1, "PARENT_MARKER_BOX");
  ts_assert_pointer_not_null(case1_box, "%s: PARENT_MARKER_BOX not found.", stage);
  WbFieldRef case1_box_size_field = wb_supervisor_node_get_field(case1_box, "size");
  ts_assert_pointer_not_null(case1_box_size_field, "%s: PARENT_MARKER_BOX size field not found.", stage);
  const double *case1_box_size = wb_supervisor_field_get_sf_vec3f(case1_box_size_field);
  ts_assert_doubles_in_delta(3, case1_box_size, expected_box_size, DELTA,
                             "%s: CASE1 marker box size changed (unexpected template regeneration).", stage);

  // Case 2: Template PROTO whose own translation, rotation, and HingeJoint position are template regenerators.
  WbNodeRef case2 = wb_supervisor_node_get_from_def("CASE2");
  ts_assert_pointer_not_null(case2, "%s: CASE2 node not found.", stage);

  const double expected_case2_t[3] = {1.2, 0.3, -0.4};
  const double expected_case2_r[4] = {0.0, 1.0, 0.0, 0.8};
  const double c2 = cos(0.8);
  const double s2 = sin(0.8);
  const double expected_case2_m[9] = {c2, 0.0, s2, 0.0, 1.0, 0.0, -s2, 0.0, c2};

  const double *case2_world_pos = wb_supervisor_node_get_position(case2);
  ts_assert_doubles_in_delta(3, case2_world_pos, expected_case2_t, DELTA, "%s: CASE2 position mismatch.", stage);
  ts_assert_doubles_in_delta(9, wb_supervisor_node_get_orientation(case2), expected_case2_m, DELTA,
                             "%s: CASE2 orientation mismatch.", stage);
  ts_assert_doubles_in_delta(3, wb_supervisor_field_get_sf_vec3f(wb_supervisor_node_get_field(case2, "translation")),
                             expected_case2_t, DELTA, "%s: CASE2 translation field mismatch.", stage);
  ts_assert_doubles_in_delta(4, wb_supervisor_field_get_sf_rotation(wb_supervisor_node_get_field(case2, "rotation")),
                             expected_case2_r, DELTA, "%s: CASE2 rotation field mismatch.", stage);

  const double case2_pos = wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(case2, "position"));
  ts_assert_double_in_delta(case2_pos, 0.65, DELTA, "%s: CASE2 position field mismatch.", stage);

  WbNodeRef case2_joint_params = wb_supervisor_node_get_from_proto_def(case2, "REGENERATOR_JOINT_PARAMS");
  ts_assert_pointer_not_null(case2_joint_params, "%s: REGENERATOR_JOINT_PARAMS not found.", stage);
  const double joint_pos = wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(case2_joint_params, "position"));
  ts_assert_double_in_delta(joint_pos, 0.65, DELTA, "%s: REGENERATOR_JOINT_PARAMS position mismatch.", stage);

  WbNodeRef case2_box = wb_supervisor_node_get_from_proto_def(case2, "REGENERATOR_ENDPOINT_BOX");
  ts_assert_pointer_not_null(case2_box, "%s: REGENERATOR_ENDPOINT_BOX not found.", stage);
  WbFieldRef case2_box_size_field = wb_supervisor_node_get_field(case2_box, "size");
  ts_assert_pointer_not_null(case2_box_size_field, "%s: REGENERATOR_ENDPOINT_BOX size field not found.", stage);
  const double *case2_box_size = wb_supervisor_field_get_sf_vec3f(case2_box_size_field);
  ts_assert_doubles_in_delta(3, case2_box_size, expected_box_size, DELTA,
                             "%s: CASE2 endpoint box size changed (unexpected template regeneration).", stage);

  // Case 3: Out-of-bounds hidden position_0_5 fails restoration and preserves the original pose.
  WbNodeRef case3 = wb_supervisor_node_get_from_def("CASE3");
  ts_assert_pointer_not_null(case3, "%s: CASE3 node not found.", stage);

  const double expected_case3_t[3] = {-2.0, 0.5, 1.0};
  const double expected_case3_r[4] = {0.0, 0.0, 1.0, 0.5};
  const double c3 = cos(0.5);
  const double s3 = sin(0.5);
  const double expected_case3_m[9] = {c3, -s3, 0.0, s3, c3, 0.0, 0.0, 0.0, 1.0};

  const double *case3_pos = wb_supervisor_node_get_position(case3);
  ts_assert_doubles_in_delta(3, case3_pos, expected_case3_t, DELTA,
                             "%s: CASE3 original position was not preserved (got %.6f %.6f %.6f).", stage, case3_pos[0],
                             case3_pos[1], case3_pos[2]);
  ts_assert_doubles_in_delta(9, wb_supervisor_node_get_orientation(case3), expected_case3_m, DELTA,
                             "%s: CASE3 original orientation was not preserved.", stage);
  const double *case3_t = wb_supervisor_field_get_sf_vec3f(wb_supervisor_node_get_field(case3, "translation"));
  ts_assert_doubles_in_delta(3, case3_t, expected_case3_t, DELTA,
                             "%s: CASE3 original translation field was not preserved (got %.6f %.6f %.6f).", stage, case3_t[0],
                             case3_t[1], case3_t[2]);
  ts_assert_doubles_in_delta(4, wb_supervisor_field_get_sf_rotation(wb_supervisor_node_get_field(case3, "rotation")),
                             expected_case3_r, DELTA, "%s: CASE3 original rotation field was not preserved.", stage);
}

int main(int argc, char **argv) {
  ts_setup(argv[1]);

  wb_robot_step(TIME_STEP);

  verify_all_cases("Initial load");

  wb_supervisor_simulation_reset();
  wb_robot_step(TIME_STEP);

  verify_all_cases("After reset");

  ts_send_success();
  return EXIT_SUCCESS;
}
