#include <math.h>
#include <webots/device.h>
#include <webots/motor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
#include <webots/touch_sensor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 16

static WbDeviceTag solid_motor, sensor_motor, sensor;

static void run(int steps) {
  int i;
  for (i = 0; i < steps; i++)
    wb_robot_step(TIME_STEP);
}

static void check_torque(WbDeviceTag motor, const char *when) {
  // each motor holds a 1 kg arm horizontally, 0.3 m away from its axis
  ts_assert_double_in_delta(fabs(wb_motor_get_torque_feedback(motor)), 0.3 * 9.81, 0.05, "Wrong torque feedback of \"%s\" %s.",
                            wb_device_get_name(motor), when);
}

static void check_force(const char *when) {
  const double *f = wb_touch_sensor_get_values(sensor);
  ts_assert_vec3_in_delta(f[0], f[1], f[2], 0.0, 0.0, -9.81, 0.1, "Wrong values of the \"force-3d\" TouchSensor %s.", when);
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  solid_motor = wb_robot_get_device("solid motor");
  sensor_motor = wb_robot_get_device("sensor motor");
  sensor = wb_robot_get_device("sensor");
  wb_motor_enable_torque_feedback(solid_motor, TIME_STEP);
  wb_motor_enable_torque_feedback(sensor_motor, TIME_STEP);
  wb_touch_sensor_enable(sensor, TIME_STEP);

  run(50);
  check_torque(solid_motor, "before moving the end point");
  check_torque(sensor_motor, "before moving the end point");
  check_force("before moving the end point");

  // move the end points along the axis of the joints while the simulation is running:
  // the joints are set again and should keep recording the forces
  const double solid_position[3] = {0.3, 0.05, 0.0};
  const double sensor_position[3] = {-0.3, 0.05, 0.0};
  wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(wb_supervisor_node_get_from_def("SOLID"), "translation"),
                                   solid_position);
  wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(wb_supervisor_node_get_from_def("SENSOR"), "translation"),
                                   sensor_position);

  run(50);
  check_torque(solid_motor, "after moving the end point");
  check_torque(sensor_motor, "after moving the end point");
  check_force("after moving the end point");

  // the TouchSensor doesn't depend on the torque feedback of the motor
  wb_motor_disable_torque_feedback(sensor_motor);
  run(5);
  check_force("after disabling the torque feedback");

  ts_send_success();
  return EXIT_SUCCESS;
}
