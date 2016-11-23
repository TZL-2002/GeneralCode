/* Quadcopter app
 *
 * TODO FIXME: We're only receiving IMU updates at 250Hz. Why?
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

#include <systemlib/systemlib.h>
#include <systemlib/perf_counter.h>
#include <systemlib/err.h>

#include <uORB/uORB.h>
#include <uORB/topics/actuator_direct.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/ranging_report.h>

#include "Components/Logic/QuadcopterLogic.hpp"

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */

extern "C" __EXPORT int quad_main(int argc, char *argv[]);
void OnTimer(void* p);
int logicThread(int argc, char *argv[]);

const unsigned ONBOARD_FREQUENCY = 1000;  //Hz

Onboard::QuadcopterLogic logic;

void OnTimer(void* p) {
  sem_t* _sem = (sem_t*) p;
  int svalue;
  sem_getvalue(_sem, &svalue);
  if (svalue < 0)
    sem_post(_sem);
}

static void usage() {
  printf("usage:\n");
  printf("Normal operation: quad {start|stop|status}\n");
  printf("\n");
  return;
}

//UORB STUFF
struct actuator_direct_s actuatorCmds;
orb_advert_t actuatorCmds_pub_fd = 0;
int orb_sub_battery = 0;
int orb_sub_imuAccel = 0;
int orb_sub_imuGyro = 0;
int orb_sub_rangingReport = 0;

volatile unsigned numCmdsSent = 0;

int logicThread(int argc, char *argv[]) {
  if (!actuatorCmds_pub_fd) {
    memset(&actuatorCmds, 0, sizeof(actuatorCmds));
    actuatorCmds_pub_fd = orb_advertise(ORB_ID(actuator_direct), &actuatorCmds);
    printf("Advertising uorb = %d\n", int(actuatorCmds_pub_fd));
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

  static struct hrt_call ol_tick_call;
  memset(&ol_tick_call, 0, sizeof(ol_tick_call));

  printf("Started: fast_loop...\n");

  sem_t _sem;
  sem_init(&_sem, 0, 0);

  const hrt_abstime updatePeriod = 1000000 / ONBOARD_FREQUENCY;
  hrt_call_every(&ol_tick_call, updatePeriod, updatePeriod, &OnTimer, &_sem);

  perf_counter_t perf_timer_obLogic;
  perf_timer_obLogic = perf_alloc(PC_ELAPSED, "quad_logic_run");

  battery_status_s batt;
  sensor_accel_s acc;
  sensor_gyro_s gyro;
  ranging_report_s rangingReport;
  bool updated;
  while (thread_running) {
    sem_wait(&_sem);
    perf_begin(perf_timer_obLogic);

    //TODO: set inputs

    updated = false;
    orb_check(orb_sub_battery, &updated);
    if (updated) {
      orb_copy(ORB_ID(battery_status), orb_sub_battery, &batt);
      logic.SetBatteryMeasurement(batt.voltage_v, batt.current_a);
    }
    updated = false;
    orb_check(orb_sub_imuAccel, &updated);
    if (updated) {
      orb_copy(ORB_ID(sensor_accel), orb_sub_imuAccel, &acc);
      logic.SetIMUMeasurementAccelerometer(acc.x, acc.y, acc.z);
    }
    updated = false;
    orb_check(orb_sub_imuGyro, &updated);
    if (updated) {
      orb_copy(ORB_ID(sensor_gyro), orb_sub_imuGyro, &gyro);
      logic.SetIMUMeasurementRateGyro(gyro.x, gyro.y, gyro.z);
    }
    updated = false;
    orb_check(orb_sub_rangingReport, &updated);
    if (updated) {
      orb_copy(ORB_ID(ranging_report), orb_sub_rangingReport, &rangingReport);
      logic.SetUWBRange(rangingReport.rangeTargetId,
                        rangingReport.range,
                        Vec3f(rangingReport.targetPos),
                        rangingReport.targetCov);
    }

    logic.Run();

    actuatorCmds.nvalues = 4;
    for (int i = 0; i < 4; i++) {
      actuatorCmds.values[i] = logic.GetMotorSpeedCmd(i);
      int res = orb_publish(ORB_ID(actuator_direct), actuatorCmds_pub_fd,
                            &actuatorCmds);
      if (res < 0) {
        thread_running = false;
        printf("Error publishing to uorb = %d\n", res);
        continue;
      }
      numCmdsSent++;
    }

    //TODO outputs

    perf_end(perf_timer_obLogic);
  }

  hrt_cancel(&ol_tick_call);
  usleep(100);
  sem_destroy(&_sem);

  printf("Exiting: fast_loop\n");

  return 0;
}

int quad_main(int argc, char *argv[]) {

  if (argc < 1) {
    usage();
    return -1;
  }

  if (!strcmp(argv[1], "start")) {
    if (thread_running) {
      printf("Thread already running\n");
      return 0;
    }

    thread_running = true;

    daemon_task = px4_task_spawn_cmd("logic_quad", SCHED_DEFAULT,
    SCHED_PRIORITY_DEFAULT,
                                     4096, logicThread, (char * const *) NULL);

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
    OnTimer(nullptr);

    printf("done!\n");
    return 0;
  }

  if (!strcmp(argv[1], "test") || !strcmp(argv[1], "t")) {
    if (argc < 2) {
      usage();
      return -1;
    }

    //TODO: test modes
  }

  if (!strcmp(argv[1], "status")) {
    if (thread_running) {
      printf("quad is running.\n");
      printf("\tpublished %d cmds\n", numCmdsSent);
      logic.PrintStatus();
    } else {
      printf("\tquad not started\n");
    }
    return 0;
  }

  usage();
  return -1;
}
