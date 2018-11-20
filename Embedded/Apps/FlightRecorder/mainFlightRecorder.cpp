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
#include <uORB/topics/hiperlab_quad_log.h>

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

int32_t vehId = 0;

#pragma pack(push, 1)
struct LogStruct {
  uint8_t packetsPresent;
  uint32_t time_ms;
  float sensor_acc_x;
  float sensor_acc_y;
  float sensor_acc_z;
  float sensor_gyro_x;
  float sensor_gyro_y;
  float sensor_gyro_z;
  float sensor_imu_temp;
  float sensor_baro_press;
  float sensor_batt_volt;
  float sensor_batt_current;
  uint8_t quad_state;
  float quad_est_pos_x;
  float quad_est_pos_y;
  float quad_est_pos_z;
  float quad_est_vel_x;
  float quad_est_vel_y;
  float quad_est_vel_z;
  float quad_est_att_1;
  float quad_est_att_2;
  float quad_est_att_3;
  float quad_cmd_mot_spd_0;
  float quad_cmd_mot_spd_1;
  float quad_cmd_mot_spd_2;
  float quad_cmd_mot_spd_3;
  float quad_cmd_debug_float_0;
  float quad_cmd_debug_float_1;
  float quad_cmd_debug_float_2;
  float quad_cmd_debug_float_3;
  float quad_cmd_debug_float_4;
  float quad_cmd_debug_float_5;

  uint8_t radioCmd_type;
  uint8_t radioCmd_flags;
  float radioCmd_floats_0;
  float radioCmd_floats_1;
  float radioCmd_floats_2;
  float radioCmd_floats_3;
  float radioCmd_floats_4;
  float radioCmd_floats_5;
  float radioCmd_floats_6;
  float radioCmd_floats_7;
  float radioCmd_floats_8;
  float radioCmd_floats_9;

  uint8_t uwb_request_id;

  uint8_t uwb_responder_id;
  float uwb_responder_range;
};
#pragma pack(pop)

unsigned numWrittenQuad(0);
unsigned numWrittenRadioCmd(0);
unsigned numWrittenUWBRequest(0);
unsigned numWrittenUWBResponse(0);

unsigned flightRec_numTimeouts = 0;

perf_counter_t pt_loop = perf_alloc(PC_ELAPSED, "flightrecorder_loop");
perf_counter_t pt_write = perf_alloc(PC_ELAPSED, "flightrecorder_write");

//LOG FILES:
FILE *fp_log = 0;

static void usage() {
  printf("usage:\n");
  printf("Normal operation: flightrecorder {start|stop|status}\n");
  printf("\n");
  return;
}

//UORB STUFF
static int orb_sub_quadLogger = 0;

int flightrecorder_thread(int argc, char *argv[]) {

  if (!orb_sub_quadLogger) {
    orb_sub_quadLogger = orb_subscribe(ORB_ID(hiperlab_quad_log));
  }

  fp_log = fopen("/fs/microsd/flightrecorder.log", "wb");
  if (!fp_log) {
    printf("Failed to open flightrecorder.log\n");
    return -1;
  }

  irqstate_t flags = enter_critical_section();
  //Write vehicle ID and some test characters, to get going
  fwrite(&vehId, sizeof(vehId), 1, fp_log);
  {
    //write test characters:
    float test_float = float(M_PI);  //make sure we can read floats
    uint64_t test_uint64 = 3141592653589793238;  //test endedness
    fwrite(&test_uint64, sizeof(test_uint64), 1, fp_log);
    fwrite(&test_float, sizeof(test_float), 1, fp_log);
  }
  leave_critical_section(flags);

  hiperlab_quad_log_s qLog;
  bool updated;

  //For now, we just tie this to the IMU, log w/ each IMU:
  px4_pollfd_struct_t fds[1];
  fds[0].fd = orb_sub_quadLogger;
  fds[0].events = POLLIN;

  const unsigned POLL_TIMEOUT_ms = 50;  //We don't really use this

  static LogStruct l;
  thread_running = true;
  while (thread_running) {
    int poll_ret = px4_poll(fds, 1, POLL_TIMEOUT_ms);

    if (poll_ret == 0) {
      flightRec_numTimeouts++;
      //but continue to check other subscriptions
    }

    perf_begin(pt_loop);

    updated = false;
    orb_check(orb_sub_quadLogger, &updated);
    if (!updated) {
      continue;
    }
    orb_copy(ORB_ID(hiperlab_quad_log), orb_sub_quadLogger, &qLog);

    l.packetsPresent = 0;
    l.time_ms = qLog.time_ms;
    l.sensor_acc_x = qLog.sensor_acc_x;
    l.sensor_acc_y = qLog.sensor_acc_y;
    l.sensor_acc_z = qLog.sensor_acc_z;
    l.sensor_gyro_x = qLog.sensor_gyro_x;
    l.sensor_gyro_y = qLog.sensor_gyro_y;
    l.sensor_gyro_z = qLog.sensor_gyro_z;
    l.sensor_imu_temp = qLog.sensor_imu_temp;
    l.sensor_baro_press = qLog.sensor_baro_press;
    l.sensor_batt_volt = qLog.sensor_batt_volt;
    l.sensor_batt_current = qLog.sensor_batt_current;
    l.quad_est_pos_x = qLog.quad_est_pos_x;
    l.quad_est_pos_y = qLog.quad_est_pos_y;
    l.quad_est_pos_z = qLog.quad_est_pos_z;
    l.quad_est_vel_x = qLog.quad_est_vel_x;
    l.quad_est_vel_y = qLog.quad_est_vel_y;
    l.quad_est_vel_z = qLog.quad_est_vel_z;
    l.quad_est_att_1 = qLog.quad_est_att_1;
    l.quad_est_att_2 = qLog.quad_est_att_2;
    l.quad_est_att_3 = qLog.quad_est_att_3;
    l.quad_cmd_mot_spd_0 = qLog.quad_cmd_mot_spd_0;
    l.quad_cmd_mot_spd_1 = qLog.quad_cmd_mot_spd_1;
    l.quad_cmd_mot_spd_2 = qLog.quad_cmd_mot_spd_2;
    l.quad_cmd_mot_spd_3 = qLog.quad_cmd_mot_spd_3;
    l.quad_cmd_debug_float_0 = qLog.quad_cmd_debug_float_0;
    l.quad_cmd_debug_float_1 = qLog.quad_cmd_debug_float_1;
    l.quad_cmd_debug_float_2 = qLog.quad_cmd_debug_float_2;
    l.quad_cmd_debug_float_3 = qLog.quad_cmd_debug_float_3;
    l.quad_cmd_debug_float_4 = qLog.quad_cmd_debug_float_4;
    l.quad_cmd_debug_float_5 = qLog.quad_cmd_debug_float_5;
    l.quad_state = qLog.quad_state;
    numWrittenQuad++;

    if (qLog.radioCmd_is_new) {
      l.packetsPresent |= 0x01;
      l.radioCmd_type = qLog.radioCmd_type;
      l.radioCmd_flags = qLog.radioCmd_flags;
      l.radioCmd_floats_0 = qLog.radioCmd_floats_0;
      l.radioCmd_floats_1 = qLog.radioCmd_floats_1;
      l.radioCmd_floats_2 = qLog.radioCmd_floats_2;
      l.radioCmd_floats_3 = qLog.radioCmd_floats_3;
      l.radioCmd_floats_4 = qLog.radioCmd_floats_4;
      l.radioCmd_floats_5 = qLog.radioCmd_floats_5;
      l.radioCmd_floats_6 = qLog.radioCmd_floats_6;
      l.radioCmd_floats_7 = qLog.radioCmd_floats_7;
      l.radioCmd_floats_8 = qLog.radioCmd_floats_8;
      l.radioCmd_floats_9 = qLog.radioCmd_floats_9;
      numWrittenRadioCmd++;
    }

    if (qLog.uwb_request_is_new) {
      l.packetsPresent |= 0x02;
      l.uwb_request_id = qLog.uwb_request_id;
      numWrittenUWBRequest++;
    }

    if (qLog.uwb_range_is_new) {
      l.packetsPresent |= 0x04;
      l.uwb_responder_id = qLog.uwb_responder_id;
      l.uwb_responder_range = qLog.uwb_responder_range;
      numWrittenUWBResponse++;
    }

    //write to file
    {
      perf_begin(pt_write);
      //hiperlab hack, unclear why we need this, but otherwise we get preempted by UWB(?) //suggests sd card not set up correctly.
      size_t sizeWritten = 0;
      flags = enter_critical_section();
      sizeWritten += fwrite(&l, sizeof(LogStruct), 1, fp_log);
      //done writing
      leave_critical_section(flags);

      if (sizeWritten != 1) {
        thread_running = false;
        printf("[flightrecorder] Write failed on a packet [%d/%d]\n",
               int(sizeWritten), int(1));
        print_status();
        return -1;
      }
      perf_end(pt_write);
    }

  }

  fclose(fp_log);

  return 0;
}

void print_status() {
  static unsigned lastTime = 0;
  float dt = (hwtimer.GetMicroSeconds() - lastTime) * 1e-6f;
  lastTime = hwtimer.GetMicroSeconds();

  printf("Flight recorder \n");
  printf("----------------\n");
  printf("Num poll timeouts (total) = %d\n", int(flightRec_numTimeouts));
  printf(
      "Num packets recorded since last call: (total), over dt=%.3fs, each size=%dbytes\n",
      double(dt), int(sizeof(LogStruct)));
  printf("\tQuad        : %d @ %fHz\n", numWrittenQuad,
         double(numWrittenQuad / dt));
  numWrittenQuad = 0;
  printf("\tRadio cmd   : %d @ %fHz\n", numWrittenRadioCmd,
         double(numWrittenRadioCmd / dt));
  numWrittenRadioCmd = 0;
  printf("\tUWB request : %d @ %fHz\n", numWrittenUWBRequest,
         double(numWrittenUWBRequest / dt));
  numWrittenUWBRequest = 0;
  printf("\tUWB response: %d @ %fHz\n", numWrittenUWBResponse,
         double(numWrittenUWBResponse / dt));
  numWrittenUWBResponse = 0;
  printf("\n\n");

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
