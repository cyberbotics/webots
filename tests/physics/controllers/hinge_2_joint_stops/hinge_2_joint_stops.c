/*
 * Checks that both axes of a Hinge2Joint are held at their minStop and maxStop, in torque and in velocity control,
 * starting from a zero and from a non-zero initial position, and that the position of the second axis stays continuous
 * when it turns by more than a quarter of a turn per step.
 */

#include <math.h>
#include <stdio.h>

#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define N_JOINTS 2
#define N_AXES 2
#define TORQUE 0.05
#define VELOCITY 0.5
#define AT_STOP_DELTA 0.01
#define RUNAWAY_DELTA 0.1
#define SPIN_VELOCITY 300.0

static const char *joint_names[N_JOINTS] = {"zero", "offset"};
static const double min_stops[N_AXES] = {-0.3, -0.4};
static const double max_stops[N_AXES] = {0.5, 0.6};

static WbDeviceTag motors[N_JOINTS][N_AXES];
static WbDeviceTag sensors[N_JOINTS][N_AXES];

// Runs the simulation for the given duration, checking at every step that no axis goes past its stops, then checks
// that every axis rests at the stop given by direction (1: maxStop, -1: minStop).
static void check_stops(int time_step, double duration, int direction, const char *control) {
  const int steps = (int)(duration * 1000.0 / time_step);
  for (int s = 0; s < steps; ++s) {
    wb_robot_step(time_step);
    for (int j = 0; j < N_JOINTS; ++j) {
      for (int a = 0; a < N_AXES; ++a) {
        const double position = wb_position_sensor_get_value(sensors[j][a]);
        ts_assert_boolean_equal(position > min_stops[a] - RUNAWAY_DELTA && position < max_stops[a] + RUNAWAY_DELTA,
                                "%s control: axis %d of the '%s' Hinge2Joint went past its stops [%g, %g]: position %g.",
                                control, a + 1, joint_names[j], min_stops[a], max_stops[a], position);
      }
    }
  }
  for (int j = 0; j < N_JOINTS; ++j) {
    for (int a = 0; a < N_AXES; ++a) {
      const double position = wb_position_sensor_get_value(sensors[j][a]);
      const double stop = direction > 0 ? max_stops[a] : min_stops[a];
      ts_assert_double_in_delta(position, stop, AT_STOP_DELTA,
                                "%s control: axis %d of the '%s' Hinge2Joint is not held at its %s %g: position %g.", control,
                                a + 1, joint_names[j], direction > 0 ? "maxStop" : "minStop", stop, position);
    }
  }
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  const int time_step = (int)wb_robot_get_basic_time_step();
  char name[64];
  for (int j = 0; j < N_JOINTS; ++j) {
    for (int a = 0; a < N_AXES; ++a) {
      snprintf(name, sizeof(name), "%s motor%d", joint_names[j], a + 1);
      motors[j][a] = wb_robot_get_device(name);
      snprintf(name, sizeof(name), "%s sensor%d", joint_names[j], a + 1);
      sensors[j][a] = wb_robot_get_device(name);
      wb_position_sensor_enable(sensors[j][a], time_step);
    }
  }

  // torque control: push every axis into its maxStop, then into its minStop
  for (int direction = 1; direction >= -1; direction -= 2) {
    for (int j = 0; j < N_JOINTS; ++j) {
      for (int a = 0; a < N_AXES; ++a)
        wb_motor_set_torque(motors[j][a], direction * TORQUE);
    }
    check_stops(time_step, 2.0, direction, "torque");
  }

  // velocity control: drive every axis into its maxStop, then into its minStop
  for (int direction = 1; direction >= -1; direction -= 2) {
    for (int j = 0; j < N_JOINTS; ++j) {
      for (int a = 0; a < N_AXES; ++a) {
        wb_motor_set_position(motors[j][a], INFINITY);
        wb_motor_set_velocity(motors[j][a], direction * VELOCITY);
      }
    }
    check_stops(time_step, 2.5, direction, "velocity");
  }

  // spin the second axis of a joint without stops fast: at 300 rad/s and 8 ms per step, the angular velocity times the
  // step is 2.4 rad, which is enough to make a wrong rate-based estimate pick the wrong turn when the measured angle is
  // unwrapped (ODE turns the body by 2 atan(2.4 / 2) = 1.75 rad per step): the position must keep increasing
  WbDeviceTag spin_motor = wb_robot_get_device("spin motor2");
  WbDeviceTag spin_sensor = wb_robot_get_device("spin sensor2");
  wb_position_sensor_enable(spin_sensor, time_step);
  wb_motor_set_position(spin_motor, INFINITY);
  wb_motor_set_velocity(spin_motor, SPIN_VELOCITY);
  wb_robot_step(62 * time_step);  // reach the target velocity
  double previous_position = wb_position_sensor_get_value(spin_sensor);
  for (int s = 0; s < 50; ++s) {
    wb_robot_step(time_step);
    const double position = wb_position_sensor_get_value(spin_sensor);
    const double increment = position - previous_position;
    ts_assert_boolean_equal(increment > 1.0 && increment < M_PI,
                            "The position of the second axis of a Hinge2Joint turning at %g rad/s changed by %g rad in one "
                            "step instead of increasing by between 1 rad and pi rad.",
                            SPIN_VELOCITY, increment);
    previous_position = position;
  }

  ts_send_success();
  return EXIT_SUCCESS;
}
