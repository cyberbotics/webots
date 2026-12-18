#include <webots/robot.h>
#include <webots/touch_sensor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 16

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  // the robot has no Physics node: the sensors are linked to the static environment by a fixed joint or by a SliderJoint
  const WbDeviceTag fixed_force = wb_robot_get_device("fixed force");
  const WbDeviceTag fixed_force_3d = wb_robot_get_device("fixed force-3d");
  const WbDeviceTag joint_force = wb_robot_get_device("joint force");
  const WbDeviceTag joint_force_3d = wb_robot_get_device("joint force-3d");
  wb_touch_sensor_enable(fixed_force, TIME_STEP);
  wb_touch_sensor_enable(fixed_force_3d, TIME_STEP);
  wb_touch_sensor_enable(joint_force, TIME_STEP);
  wb_touch_sensor_enable(joint_force_3d, TIME_STEP);

  int i;
  for (i = 0; i < 125; i++)
    wb_robot_step(TIME_STEP);

  // each sensor weighs 1 kg and carries a load of 9 kg
  const double weight = 10.0 * 9.81;
  ts_assert_double_in_delta(wb_touch_sensor_get_value(fixed_force), weight, 1.0,
                            "Wrong value of the \"force\" TouchSensor fixed to a static parent.");
  const double *f = wb_touch_sensor_get_values(fixed_force_3d);
  ts_assert_vec3_in_delta(f[0], f[1], f[2], 0.0, 0.0, -weight, 1.0,
                          "Wrong values of the \"force-3d\" TouchSensor fixed to a static parent.");
  ts_assert_double_in_delta(wb_touch_sensor_get_value(joint_force), weight, 1.0,
                            "Wrong value of the \"force\" TouchSensor linked to a static parent by a joint.");
  f = wb_touch_sensor_get_values(joint_force_3d);
  ts_assert_vec3_in_delta(f[0], f[1], f[2], 0.0, 0.0, -weight, 1.0,
                          "Wrong values of the \"force-3d\" TouchSensor linked to a static parent by a joint.");

  ts_send_success();
  return EXIT_SUCCESS;
}
