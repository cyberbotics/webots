#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  WbNodeRef container = wb_supervisor_node_get_from_def("CONTAINER");
  ts_assert_pointer_not_null(container, "The RedefinedFieldContainer instance was not found.");

  WbNodeRef internal_group = wb_supervisor_node_get_from_proto_def(container, "INTERNAL_GROUP");
  ts_assert_pointer_not_null(internal_group, "The internal group of the RedefinedFieldBase instance was not found.");

  WbFieldRef children = wb_supervisor_node_get_field(internal_group, "children");
  ts_assert_int_equal(wb_supervisor_field_get_count(children), 1,
                      "The internal group should contain exactly one child but contains %d.",
                      wb_supervisor_field_get_count(children));

  ts_send_success();
  return EXIT_SUCCESS;
}
