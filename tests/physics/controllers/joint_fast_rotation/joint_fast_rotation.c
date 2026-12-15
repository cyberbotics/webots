/*
 * Checks that the position of a HingeJoint, of both axes of a Hinge2Joint and of the first and third axes of a BallJoint stays
 * continuous when the joint velocity exceeds about 5.6 rad per step. The quaternion update of ODE turns a body by
 * 2 atan(w dt / 2) per step, so the position must increase by that angle at every step.
 */

#include <math.h>
#include <stdio.h>

#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define N_AXES 5
#define VELOCITY 800.0      // rad/s
#define BALL_INERTIA 0.004  // kg m^2: 2/5 m r^2 for the balls of 1 kg and 0.1 m radius

static const char *axis_names[N_AXES] = {"hinge", "hinge2 axis1", "hinge2 axis2", "ball axis1", "ball axis3"};

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  const int time_step = (int)wb_robot_get_basic_time_step();
  const double dt = time_step / 1000.0;
  // 2.54 rad per step at 800 rad/s and 8 ms, whereas 800 rad/s * 8 ms = 6.4 rad
  const double expected_increment = 2.0 * atan(0.5 * VELOCITY * dt);
  // the former estimate of the increment, VELOCITY * dt, picks the wrong turn only when it is more than pi away from the
  // actual increment, i.e. when VELOCITY * dt exceeds about 5.6 rad
  ts_assert_double_is_bigger(VELOCITY * dt - expected_increment, M_PI,
                             "VELOCITY * basicTimeStep = %g rad does not exceed about 5.6 rad, so the test cannot fail.",
                             VELOCITY * dt);

  WbDeviceTag sensors[N_AXES];
  double max_torque = INFINITY;
  for (int i = 0; i < N_AXES; ++i) {
    char name[32];
    snprintf(name, sizeof(name), "%s motor", axis_names[i]);
    const WbDeviceTag motor = wb_robot_get_device(name);
    snprintf(name, sizeof(name), "%s sensor", axis_names[i]);
    sensors[i] = wb_robot_get_device(name);
    wb_position_sensor_enable(sensors[i], time_step);
    wb_motor_set_position(motor, INFINITY);
    wb_motor_set_velocity(motor, VELOCITY);
    max_torque = fmin(max_torque, wb_motor_get_max_torque(motor));
  }

  // each motor accelerates its ball by maxTorque / BALL_INERTIA = 2500 rad/s^2, so it reaches VELOCITY after
  // VELOCITY * BALL_INERTIA / maxTorque = 0.32 s, i.e. 40 steps of 8 ms
  const int warm_up_steps = (int)ceil(VELOCITY * BALL_INERTIA / max_torque / dt);
  wb_robot_step(warm_up_steps * time_step);

  double previous_positions[N_AXES];
  for (int i = 0; i < N_AXES; ++i)
    previous_positions[i] = wb_position_sensor_get_value(sensors[i]);
  for (int s = 0; s < 50; ++s) {
    wb_robot_step(time_step);
    for (int i = 0; i < N_AXES; ++i) {
      const double position = wb_position_sensor_get_value(sensors[i]);
      const double increment = position - previous_positions[i];
      // the increment modulo 2 pi does not depend on the jumps: it checks that the joint turns at VELOCITY (within about
      // 70 rad/s)
      const double turn = increment - 2.0 * M_PI * round(increment / (2.0 * M_PI));
      ts_assert_double_in_delta(turn, expected_increment, 0.05,
                                "The %s turned by %g rad in one step instead of %g rad: it does not turn at %g rad/s.",
                                axis_names[i], turn, expected_increment, VELOCITY);
      ts_assert_double_in_delta(increment, expected_increment, 0.1,
                                "The position of the %s turning at %g rad/s changed by %g rad in one step instead of %g rad.",
                                axis_names[i], VELOCITY, increment, expected_increment);
      previous_positions[i] = position;
    }
  }

  ts_send_success();
  return EXIT_SUCCESS;
}
