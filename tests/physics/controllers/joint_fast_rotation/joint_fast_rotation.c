/*
 * Checks that the position of a HingeJoint, of both axes of a Hinge2Joint and of the first axis of a BallJoint stays continuous
 * when the joint turns by more than half a turn per step. The quaternion update of ODE turns a body by 2 atan(w dt / 2) per
 * step, so the position must increase by that angle at every step.
 */

#include <math.h>
#include <stdio.h>

#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define N_AXES 4
#define VELOCITY 800.0

static const char *axis_names[N_AXES] = {"hinge", "hinge2 axis1", "hinge2 axis2", "ball axis1"};

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  const int time_step = (int)wb_robot_get_basic_time_step();
  // 2.54 rad per step at 800 rad/s and 8 ms, whereas 800 rad/s * 8 ms = 6.4 rad
  const double expected_increment = 2.0 * atan(0.5 * VELOCITY * time_step / 1000.0);

  WbDeviceTag sensors[N_AXES];
  for (int i = 0; i < N_AXES; ++i) {
    char name[32];
    snprintf(name, sizeof(name), "%s motor", axis_names[i]);
    const WbDeviceTag motor = wb_robot_get_device(name);
    snprintf(name, sizeof(name), "%s sensor", axis_names[i]);
    sensors[i] = wb_robot_get_device(name);
    wb_position_sensor_enable(sensors[i], time_step);
    wb_motor_set_position(motor, INFINITY);
    wb_motor_set_velocity(motor, VELOCITY);
  }

  wb_robot_step(62 * time_step);  // reach the target velocity

  double previous_positions[N_AXES];
  for (int i = 0; i < N_AXES; ++i)
    previous_positions[i] = wb_position_sensor_get_value(sensors[i]);
  for (int s = 0; s < 50; ++s) {
    wb_robot_step(time_step);
    for (int i = 0; i < N_AXES; ++i) {
      const double position = wb_position_sensor_get_value(sensors[i]);
      const double increment = position - previous_positions[i];
      ts_assert_double_in_delta(increment, expected_increment, 0.1,
                                "The position of the %s turning at %g rad/s changed by %g rad in one step instead of %g rad.",
                                axis_names[i], VELOCITY, increment, expected_increment);
      previous_positions[i] = position;
    }
  }

  ts_send_success();
  return EXIT_SUCCESS;
}
