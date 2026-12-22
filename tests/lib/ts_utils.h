#ifndef TSE_UTILS_H
#define TSE_UTILS_H

#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <sys/types.h>
#include <unistd.h>
#endif

#include <webots/camera.h>
#include <webots/device.h>
#include <webots/emitter.h>
#include <webots/lidar.h>
#include <webots/nodes.h>
#include <webots/range_finder.h>
#include <webots/robot.h>

static const char *ts_results_filename = "../../../output.txt";
static char ts_test_name[256];
static bool ts_setup_done = false;
static bool ts_disable_output_log_flag = false;
static WbDeviceTag ts_emitter = 0;

static void ts_notify_controller_status(bool running) {
  if (ts_emitter == 0)
    ts_emitter = wb_robot_get_device("ts_emitter");

  char msg[256];
#ifdef _WIN32
  const int len = snprintf(msg, sizeof(msg), "ts %d %lu", running, GetCurrentProcessId());
#else
  const int len = snprintf(msg, sizeof(msg), "ts %d %d", running, getpid());
#endif
  assert(len > 0 && len < (int)sizeof(msg));
  wb_emitter_send(ts_emitter, msg, len);
}

void ts_set_test_name(const char *test_name) {
  int len = (int)strlen(test_name);
  int i;

  // remove the full path

  for (i = len - 1; i >= 0; i--) {
    if (test_name[i] == '/' || test_name[i] == '\\')
      break;
  }

  strcpy(ts_test_name, &test_name[i + 1]);

  // keep the basename (remove the .exe extension)
  for (i = 0; i < 256; i++) {
    if (ts_test_name[i] == '.')
      ts_test_name[i] = '\0';
  }
}

void ts_setup(const char *test_name) {
  wb_robot_init();

  ts_set_test_name(test_name);
  ts_setup_done = true;
  ts_notify_controller_status(true);
}

void ts_disable_output_log() {
  ts_disable_output_log_flag = true;
}

void ts_send_success() {
  assert(ts_setup_done);

  // write the result to the file
  if (!ts_disable_output_log_flag) {
    FILE *f = fopen(ts_results_filename, "a");
    fprintf(f, "OK: %s\n", ts_test_name);
    fclose(f);
  }

  // write the result to the console
  printf("OK: %s\n", ts_test_name);
  ts_notify_controller_status(false);

  wb_robot_cleanup();
  exit(EXIT_SUCCESS);
}

bool ts_is_pointer_size_64_bits() {
  return (sizeof(void *) == 8);
}

static void ts_save_range_image(const char *filename, const float *image, int width, int height) {
  if (!image)
    return;
  FILE *f = fopen(filename, "w");
  if (!f)
    return;
  for (int y = 0; y < height; y++) {
    for (int x = 0; x < width; x++)
      fprintf(f, "%g ", image[y * width + x]);
    fprintf(f, "\n");
  }
  fclose(f);
}

// When a test fails in the test suite, what its cameras, range-finders and lidars currently measure is saved to help
// understanding the failure. The test suite gives the folder to use in the TEST_SUITE_DIAGNOSTICS_PATH environment variable.
static void ts_save_device_measurements() {
  const char *path = getenv("TEST_SUITE_DIAGNOSTICS_PATH");
  if (!path || !path[0])
    return;

  const int device_count = wb_robot_get_number_of_devices();
  for (int i = 0; i < device_count; i++) {
    const WbDeviceTag tag = wb_robot_get_device_by_index(i);
    const WbNodeType type = wb_device_get_node_type(tag);
    if (type != WB_NODE_CAMERA && type != WB_NODE_RANGE_FINDER && type != WB_NODE_LIDAR)
      continue;

    char device_name[64];
    snprintf(device_name, sizeof(device_name), "%s", wb_device_get_name(tag));
    for (char *c = device_name; *c; c++) {
      if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '-'))
        *c = '_';
    }
    char filename[1024];
    snprintf(filename, sizeof(filename), "%s/%s_%s.%s", path, ts_test_name, device_name,
             type == WB_NODE_CAMERA ? "png" : "txt");

    if (type == WB_NODE_CAMERA) {
      if (wb_camera_get_sampling_period(tag) > 0 && wb_camera_get_image(tag))
        wb_camera_save_image(tag, filename, 100);
    } else if (type == WB_NODE_RANGE_FINDER) {
      if (wb_range_finder_get_sampling_period(tag) > 0)
        ts_save_range_image(filename, wb_range_finder_get_range_image(tag), wb_range_finder_get_width(tag),
                            wb_range_finder_get_height(tag));
    } else if (wb_lidar_get_sampling_period(tag) > 0)
      ts_save_range_image(filename, wb_lidar_get_range_image(tag), wb_lidar_get_horizontal_resolution(tag),
                          wb_lidar_get_number_of_layers(tag));
  }
}

// please use rather the assertion tests that this function
void ts_v_send_error_and_exit(const char *error_format, va_list args) {
  assert(ts_setup_done);

  // copy va_list to use it twice
  va_list copied_args;
  va_copy(copied_args, args);

  // write the result to the file
  if (!ts_disable_output_log_flag) {
    FILE *f = fopen(ts_results_filename, "a");
    fprintf(f, "FAILURE with %s: ", ts_test_name);
    vfprintf(f, error_format, args);
    fprintf(f, "\n");
    fclose(f);
  }

  // write the result to the console
  printf("FAILURE with %s: ", ts_test_name);
  vprintf(error_format, copied_args);
  printf("\n");

  ts_save_device_measurements();

  // cleanup
  va_end(copied_args);
  ts_notify_controller_status(false);
  wb_robot_cleanup();
  exit(EXIT_FAILURE);
}

// please use rather the assertion tests that this function
void ts_send_error_and_exit(const char *error_format, ...) {
  va_list args;
  va_start(args, error_format);
  ts_v_send_error_and_exit(error_format, args);  // exits, and copies args to print them twice
  va_end(args);
}

#endif
