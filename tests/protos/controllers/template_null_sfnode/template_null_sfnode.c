/*
 * Description: Checks that a JavaScript template receives null for an empty SFNode and undefined for a missing property.
 *              The TemplateNullSFNode PROTO writes what its template read into the translation of one Pose per probe.
 */

#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

// codes written by the template of TemplateNullSFNode.proto
enum { THROWN, NULL_VALUE, UNDEFINED_VALUE, NODE_VALUE, OTHER_VALUE, KIND_COUNT };

typedef struct {
  const char *def_name;
  const char *expression;
  int expected_kind;
} Probe;

static const Probe probes[] = {
  {"EMPTY_VALUE", "fields.emptyNode.value", NULL_VALUE},
  {"EMPTY_DEFAULT_VALUE", "fields.emptyNode.defaultValue", NULL_VALUE},
  {"FILLED_VALUE", "fields.filledNode.value", NODE_VALUE},
  {"FILLED_DEFAULT_VALUE", "fields.filledNode.defaultValue", NULL_VALUE},
  {"NESTED_EMPTY_VALUE", "fields.filledNode.value.fields.texture.value", NULL_VALUE},
  {"NESTED_EMPTY_DEFAULT_VALUE", "fields.filledNode.value.fields.texture.defaultValue", NULL_VALUE},
  {"NESTED_FILLED_VALUE", "fields.filledNode.value.fields.material.value", NODE_VALUE},
  {"CLEARED_VALUE", "fields.clearedNode.value", NULL_VALUE},
  {"CLEARED_DEFAULT_VALUE", "fields.clearedNode.defaultValue", NODE_VALUE},
  {"MISSING_FIELD", "fields.missingNode", UNDEFINED_VALUE},
  {"MISSING_FIELD_PROPERTY", "fields.emptyNode.valeu", UNDEFINED_VALUE},
  {"MISSING_NESTED_FIELD", "fields.filledNode.value.fields.missingNode", UNDEFINED_VALUE}};

static const char *kind_name(int kind) {
  static const char *names[KIND_COUNT] = {"an exception", "null", "undefined", "a node", "another value"};
  if (kind < 0 || kind >= KIND_COUNT)
    return "an unknown code";
  return names[kind];
}

int main(int argc, char **argv) {
  ts_setup(argv[1]);

  WbNodeRef proto = wb_supervisor_node_get_from_def("NULL_SFNODE");
  ts_assert_pointer_not_null(proto, "The TemplateNullSFNode node was not found.");

  const int probe_count = sizeof(probes) / sizeof(probes[0]);
  for (int i = 0; i < probe_count; ++i) {
    const Probe *probe = &probes[i];
    WbNodeRef pose = wb_supervisor_node_get_from_proto_def(proto, probe->def_name);
    ts_assert_pointer_not_null(pose, "The template did not generate the %s probe.", probe->def_name);
    const double *translation = wb_supervisor_field_get_sf_vec3f(wb_supervisor_node_get_field(pose, "translation"));
    const int kind = (int)translation[0];
    ts_assert_int_equal(kind, probe->expected_kind, "'%s' should be %s in the template, but it is %s.", probe->expression,
                        kind_name(probe->expected_kind), kind_name(kind));
  }

  ts_send_success();
  return EXIT_SUCCESS;
}
