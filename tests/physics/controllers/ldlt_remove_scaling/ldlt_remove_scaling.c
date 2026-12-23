/*
 * Checks, with the physics plugin 'ldlt_remove_scaling', that dLDLTRemove() keeps the LDLT factorization of a badly scaled
 * matrix accurate when a row is removed. The Dantzig LCP solver relies on it whenever a constraint row leaves the active
 * set; with an inaccurate update it returned NaN for robots with light bodies and small inertias.
 */

#include <stdlib.h>

#include <webots/receiver.h>
#include <webots/robot.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define MAX_ERROR 1e-12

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
  ts_assert_int_equal(wb_receiver_get_data_size(receiver), (int)(3 * sizeof(double)),
                      "The physics plugin should send 3 doubles, not %d bytes.", wb_receiver_get_data_size(receiver));

  const double *result = (const double *)wb_receiver_get_data(receiver);
  ts_assert_double_equal(result[1], 0.0, "%g of %g updated factorizations have a non-positive pivot.", result[1], result[2]);
  ts_assert_boolean_equal(result[0] < MAX_ERROR,
                          "The updated factorizations differ from the matrix by up to %g (scaled), more than %g.", result[0],
                          MAX_ERROR);

  ts_send_success();
  return EXIT_SUCCESS;
}
