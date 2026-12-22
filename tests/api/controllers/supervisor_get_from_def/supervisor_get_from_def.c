#include <webots/robot.h>
#include <webots/supervisor.h>
#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 320

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  WbNodeRef proto_node = wb_supervisor_node_get_from_def("SOLID_PROTO");
  ts_assert_pointer_not_null(proto_node, "wb_supervisor_node_get_from_def(\"SOLID_PROTO\") failed");

  WbNodeRef solid_node = wb_supervisor_node_get_from_def("SOLID_PROTO_PARAMETER");
  ts_assert_pointer_not_null(solid_node, "wb_supervisor_node_get_from_def(\"SOLID_PROTO_PARAMETER\") failed");

  WbNodeRef nested_node = wb_supervisor_node_get_from_def("SOLID_PROTO.SOLID_PROTO_NESTED");
  ts_assert_pointer_not_null(nested_node, "wb_supervisor_node_get_from_def should skip levels in a DEF path");

  // The first DUPLICATE_B has no DUPLICATE_C, so the search must backtrack and use the second one.
  WbNodeRef duplicated_c = wb_supervisor_node_get_from_def("SOLID_PROTO.DUPLICATE_B.DUPLICATE_C");
  ts_assert_pointer_not_null(duplicated_c, "wb_supervisor_node_get_from_def should backtrack over duplicate DEF names");
  WbFieldRef duplicated_c_translation = wb_supervisor_node_get_field(duplicated_c, "translation");
  const double DUPLICATED_C_TRANSLATION[] = {0.1, 0.0, 0.0};
  ts_assert_doubles_in_delta(3, wb_supervisor_field_get_sf_vec3f(duplicated_c_translation), DUPLICATED_C_TRANSLATION, 0.000001,
                             "wb_supervisor_node_get_from_def should return the matching descendant of the second duplicate");

  // Both DIRECT_DUPLICATE_B nodes are direct children; the first one has no DIRECT_DUPLICATE_C.
  WbNodeRef direct_duplicated_c = wb_supervisor_node_get_from_def("SOLID_PROTO.DIRECT_DUPLICATE_B.DIRECT_DUPLICATE_C");
  ts_assert_pointer_not_null(direct_duplicated_c,
                             "wb_supervisor_node_get_from_def should backtrack over duplicate direct children");
  WbFieldRef direct_duplicated_c_translation = wb_supervisor_node_get_field(direct_duplicated_c, "translation");
  const double DIRECT_DUPLICATED_C_TRANSLATION[] = {0.4, 0.0, 0.0};
  ts_assert_doubles_in_delta(
    3, wb_supervisor_field_get_sf_vec3f(direct_duplicated_c_translation), DIRECT_DUPLICATED_C_TRANSLATION, 0.000001,
    "wb_supervisor_node_get_from_def should return the matching descendant of the second direct duplicate");

  // DUPLICATE_PRECEDENCE_CONTAINER precedes the direct DUPLICATE_PRECEDENCE_B in the world, so a plain
  // depth-first search would reach the nested one first; the direct children must nevertheless win.
  WbNodeRef precedence_c = wb_supervisor_node_get_from_def("SOLID_PROTO.DUPLICATE_PRECEDENCE_B.PRECEDENCE_C");
  ts_assert_pointer_not_null(precedence_c, "wb_supervisor_node_get_from_def should search direct children first");
  WbFieldRef precedence_c_translation = wb_supervisor_node_get_field(precedence_c, "translation");
  const double PRECEDENCE_C_TRANSLATION[] = {0.2, 0.0, 0.0};
  ts_assert_doubles_in_delta(3, wb_supervisor_field_get_sf_vec3f(precedence_c_translation), PRECEDENCE_C_TRANSLATION, 0.000001,
                             "wb_supervisor_node_get_from_def should prefer the direct child match");

  WbNodeRef missing_node = wb_supervisor_node_get_from_def("SOLID_PROTO.EMITTER");
  ts_assert_pointer_null(missing_node, "wb_supervisor_node_get_from_def should not find a node outside the base subtree");

  WbNodeRef internal_group = wb_supervisor_node_get_from_def("INTERNAL_GROUP");
  ts_assert_pointer_null(internal_group, "wb_supervisor_node_get_from_def should not return internal nodes");

  internal_group = wb_supervisor_node_get_from_proto_def(proto_node, "INTERNAL_GROUP");
  ts_assert_pointer_not_null(internal_group, "wb_supervisor_node_get_from_proto_def should return internal nodes");

  WbNodeRef emitter_node = wb_supervisor_node_get_from_proto_def(proto_node, "EMITTER");
  ts_assert_pointer_null(emitter_node, "wb_supervisor_node_get_from_proto_def should not work for non-PROTO nodes");

  WbNodeRef bo_node = wb_supervisor_node_get_from_def("BO");
  ts_assert_pointer_not_null(bo_node, "wb_supervisor_node_get_from_def(\"BO\") failed");
  bool is_proto = wb_supervisor_node_is_proto(bo_node);
  ts_assert_boolean_not_equal(is_proto, "wb_supervisor_node_is_proto should return false for BO node");
  is_proto = wb_supervisor_node_is_proto(proto_node);
  ts_assert_boolean_equal(is_proto, "wb_supervisor_node_is_proto should return true for SOLID_PROTO node");
  is_proto = wb_supervisor_node_is_proto(internal_group);
  ts_assert_boolean_not_equal(is_proto, "wb_supervisor_node_is_proto should return false for INTERNAL_GROUP node");

  if (proto_node == solid_node)
    ts_assert_boolean_equal(false, "wb_supervisor_node_get_from_def(\"SOLID_PROTO_PARAMETER\") failed, reference to proto_node "
                                   "and solid_node should be equal.");

  const double *solid_position = wb_supervisor_node_get_position(solid_node);
  const double *proto_position = wb_supervisor_node_get_position(proto_node);

  ts_assert_doubles_in_delta(3, solid_position, proto_position, 0.000001,
                             "The position of both nodes should be equal at simulation start.");

  wb_robot_step(320);

  solid_position = wb_supervisor_node_get_position(solid_node);
  proto_position = wb_supervisor_node_get_position(proto_node);

  ts_assert_doubles_in_delta(3, solid_position, proto_position, 0.000001,
                             "The position of both nodes should be equal after some steps.");

  ts_send_success();
  return EXIT_SUCCESS;
}
