/*
 * Checks, with the physics plugin 'lcp_nan_step', that the Dantzig LCP solver of ODE reports an internal error and keeps the
 * bodies finite when the step it computes along a constraint row is NaN, instead of returning NaN constraint forces.
 */

#include <stdlib.h>

#include <webots/receiver.h>
#include <webots/robot.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  const int time_step = (int)wb_robot_get_basic_time_step();
  WbDeviceTag receiver = wb_robot_get_device("receiver");
  wb_receiver_enable(receiver, time_step);

  int steps = 0;
  while (wb_receiver_get_queue_length(receiver) == 0 && steps < 10) {
    wb_robot_step(time_step);
    ++steps;
  }
  ts_assert_boolean_equal(wb_receiver_get_queue_length(receiver) > 0, "No result received from the physics plugin.");
  ts_assert_int_equal(wb_receiver_get_data_size(receiver), (int)(2 * sizeof(double)),
                      "The physics plugin should send 2 doubles, not %d bytes.", wb_receiver_get_data_size(receiver));

  const double *result = (const double *)wb_receiver_get_data(receiver);
  ts_assert_double_equal(result[0], 1.0, "The LCP solver made the body velocity NaN instead of reporting an internal error.");
  ts_assert_double_equal(result[1], 1.0, "The LCP solver reported %g internal errors instead of 1.", result[1]);

  ts_send_success();
  return EXIT_SUCCESS;
}
