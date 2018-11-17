/* HiPeRLab flight recorder
 *
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>

#include <nuttx/sched.h>

#include <px4_config.h>
#include <px4_tasks.h>
#include <px4_posix.h>

#include <perf/perf_counter.h>
#include <systemlib/err.h>
#include <parameters/param.h>

#include <uORB/uORB.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/ranging_report.h>
#include <uORB/topics/actuator_direct.h>
#include <uORB/topics/ranging_request.h>
#include <uORB/topics/radio_received.h>
#include <uORB/topics/radio_send.h>
#include <uORB/topics/radio_send_ready.h>

#include "Common/Time/HardwareTimer.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"
#include "Common/Math/Vec3.hpp"

//For the current sensor. This is ugly, should probably be moved elsewhere.
#include <fcntl.h>
#include <stdio.h>
#include <arch/board/board.h>
#include <drivers/drv_adc.h>

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */

extern "C" __EXPORT int flightrecorder_main(int argc, char *argv[]);
int flightrecorder_thread(int argc, char *argv[]);
void print_status();

static HardwareTimer hwtimer;

struct LogStruct_imu {
  uint64_t time;
  float acc_x;
  float acc_y;
  float acc_z;
  float gyro_x;
  float gyro_y;
  float gyro_z;
};

unsigned numPack_imu = 0;

//LOG FILES:
FILE *fp_imu = 0;

static void usage() {
  printf("usage:\n");
  printf("Normal operation: flightrecorder {start|stop|status}\n");
  printf("\n");
  return;
}

//UORB STUFF
static int orb_sub_actuatorCmds = 0;
static int orb_sub_rangingRequest = 0;
static int orb_sub_radioSend = 0;
static int orb_sub_battery = 0;
static int orb_sub_imuAccel = 0;
static int orb_sub_imuGyro = 0;
static int orb_sub_rangingReport = 0;
static int orb_sub_radioReceived = 0;
static int orb_sub_radioSendReady = 0;

int flightrecorder_thread(int argc, char *argv[]) {

  if (!orb_sub_actuatorCmds) {
    orb_sub_battery = orb_subscribe(ORB_ID(battery_status));
  }

  if (!orb_sub_rangingRequest) {
    orb_sub_battery = orb_subscribe(ORB_ID(battery_status));
  }

  if (!orb_sub_radioSend) {
    orb_sub_battery = orb_subscribe(ORB_ID(battery_status));
  }

  if (!orb_sub_battery) {
    orb_sub_battery = orb_subscribe(ORB_ID(battery_status));
  }

  if (!orb_sub_imuAccel) {
    orb_sub_imuAccel = orb_subscribe(ORB_ID(sensor_accel));
  }

  if (!orb_sub_imuGyro) {
    orb_sub_imuGyro = orb_subscribe(ORB_ID(sensor_gyro));
  }

  if (!orb_sub_rangingReport) {
    orb_sub_rangingReport = orb_subscribe(ORB_ID(ranging_report));
  }

  if (!orb_sub_radioReceived) {
    orb_sub_radioReceived = orb_subscribe(ORB_ID(radio_received));
  }

  if (!orb_sub_radioSendReady) {
    orb_sub_radioSendReady = orb_subscribe(ORB_ID(radio_send_ready));
  }

  fp_imu = fopen("/fs/microsd/flightrecorder_accelerometer", "wb");
  if (!fp_imu) {
    printf("Failed to open flightrecorder_accelerometer\n");
    return -1;
  }

  //Load the accelerometer corrections:
  // TODO FIXME: this should move to the driver...
  struct {
    Vec3f b;
    Vec3f k;
  } accCorr;

  bool loadSuccess = true;
  if (0 != param_get(param_find("CALIBACC_BX"), &accCorr.b.x)) {
    loadSuccess = false;
    printf("Failed to get param <CALIBACC_BX>\n");
  }
  if (0 != param_get(param_find("CALIBACC_BY"), &accCorr.b.y)) {
    loadSuccess = false;
    printf("Failed to get param <CALIBACC_BY>\n");
  }
  if (0 != param_get(param_find("CALIBACC_BZ"), &accCorr.b.z)) {
    loadSuccess = false;
    printf("Failed to get param <CALIBACC_BZ>\n");
  }
  if (0 != param_get(param_find("CALIBACC_KX"), &accCorr.k.x)) {
    loadSuccess = false;
    printf("Failed to get param <CALIBACC_KX>\n");
  }
  if (0 != param_get(param_find("CALIBACC_KY"), &accCorr.k.y)) {
    loadSuccess = false;
    printf("Failed to get param <CALIBACC_KY>\n");
  }
  if (0 != param_get(param_find("CALIBACC_KZ"), &accCorr.k.z)) {
    loadSuccess = false;
    printf("Failed to get param <CALIBACC_KZ>\n");
  }

  if (!loadSuccess) {
    printf("Failed to load params!\n");
    return -1;
  }

  battery_status_s batt;
  sensor_accel_s acc;
  sensor_gyro_s gyro;
  ranging_report_s rangingReport;
  bool updated;

  unsigned loopCounter = 0;  // for LEDs
  thread_running = true;
  while (thread_running) {
    usleep(2000);
    //todo? some sort of wait/poll here...
    loopCounter++;
    uint64_t t = hwtimer.GetMicroSeconds();

    updated = false;
    orb_check(orb_sub_battery, &updated);
    if (updated) {
      orb_copy(ORB_ID(battery_status), orb_sub_battery, &batt);
      //TODO
    }

    updated = false;
    orb_check(orb_sub_imuAccel, &updated);
    if (updated) {
      orb_copy(ORB_ID(sensor_accel), orb_sub_imuAccel, &acc);
      orb_copy(ORB_ID(sensor_gyro), orb_sub_imuGyro, &gyro);
      //TODO
      LogStruct_imu l;
      l.time = t;
      l.acc_x = acc.x;
      l.acc_y = acc.y;
      l.acc_z = acc.z;
      l.gyro_x = gyro.x;
      l.gyro_y = gyro.y;
      l.gyro_z = gyro.z;

      irqstate_t flags = enter_critical_section();  //hiperlab hack, unclear why we need this, but otherwise we get preempted by UWB(?)
      //suggests sd card not set up correctly.
      size_t sizeWritten = fwrite(&l, sizeof(l), 1, fp_imu);
      leave_critical_section(flags);
      if (sizeWritten != 1) {
        thread_running = false;
        printf("[flightrecorder] Write failed on IMU at packet #%d\n",
               numPack_imu);
        return -1;
      }
      numPack_imu++;
    }

    updated = false;
    orb_check(orb_sub_rangingReport, &updated);
    if (updated) {
      orb_copy(ORB_ID(ranging_report), orb_sub_rangingReport, &rangingReport);
      //TODO
    }

    updated = false;
    orb_check(orb_sub_radioReceived, &updated);
    if (updated) {
//      struct radio_received_s raw;
      //TODO
    }

  }

  fclose(fp_imu);

  return 0;
}

void print_status() {
  static unsigned lastTime = 0;
  float dt = (hwtimer.GetMicroSeconds() - lastTime) * 1e-6f;
  lastTime = hwtimer.GetMicroSeconds();

  printf("Flight recorder \n");
  printf("----------------\n");
  printf("Num packets recorded since last call: (total)\n");
  printf("\tIMU \t%d @ %fHz\n", numPack_imu, double(numPack_imu / dt));
  printf("\n\n");

  numPack_imu = 0;
}

int flightrecorder_main(int argc, char *argv[]) {
  if (argc < 2) {
    usage();
    return -1;
  }

  if (!strcmp(argv[1], "start")) {
    if (thread_running) {
      printf("Thread already running\n");
      return 0;
    }

    int vehId = 0;
    if (0 != param_get(param_find("VEHICLE_ID"), &vehId)) {
      printf("Failed to get param <VEHICLE_ID>\n");
      vehId = 0;
    }

    // Set priority to 180 so that logic is higher priority than other processes
    // This allows the logic to run more consistently at 0.002s per loop
    daemon_task = px4_task_spawn_cmd("flightrecorder", SCHED_DEFAULT,
    SCHED_PRIORITY_MAX - 20,
                                     4096, flightrecorder_thread,
                                     (char * const *) NULL);

    printf("Started\n");
    return 0;
  }

  if (!strcmp(argv[1], "stop")) {
    if (!thread_running) {
      printf("thread not running\n");
      return 0;
    }
    thread_running = false;

    usleep(1000);

    printf("done!\n");
    return 0;
  }

  if (!strcmp(argv[1], "status")) {
    if (thread_running) {
      //TODO FIXME more detailed commands here.
      printf("Thread running\n");
      print_status();
    } else {
      printf("\tflightrecorder not started\n");
    }
    return 0;
  }

  printf("Unknown command\n");
  usage();
  return -1;
}
