#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

int main(int argc, char **argv) {
  ts_setup(argv[0]);
  WbNodeRef submerged = wb_supervisor_node_get_from_def("SUBMERGED");
  WbNodeRef dry = wb_supervisor_node_get_from_def("DRY");
  wb_robot_step(wb_robot_get_basic_time_step());

  const double speed = wb_supervisor_node_get_velocity(submerged)[0];
  ts_assert_double_is_bigger(speed, 0.0, "The immersed cylinder did not move with the current: %g.", speed);
  ts_assert_double_equal(wb_supervisor_node_get_velocity(dry)[0], 0.0, "The current moved a cylinder outside the fluid.");
  ts_send_success();
  return EXIT_SUCCESS;
}
