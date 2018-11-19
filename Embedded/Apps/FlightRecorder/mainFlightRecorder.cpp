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
struct LogStructQuad {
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
};
#pragma pack(pop)

#pragma pack(push, 1)
struct LogStructRadioCmd {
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
};
#pragma pack(pop)

#pragma pack(push, 1)
struct LogStructUWBRequest {
  uint8_t uwb_request_id;
};
#pragma pack(pop)

#pragma pack(push, 1)
struct LogStructUWBResponse {
  uint8_t uwb_responder_id;
  float uwb_responder_range;
};
#pragma pack(pop)

unsigned numWrittenQuad(0);
unsigned numWrittenRadioCmd(0);
unsigned numWrittenUWBRequest(0);
unsigned numWrittenUWBResponse(0);

unsigned flightRec_numTimeouts = 0;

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

  hiperlab_quad_log_s qLog;
  bool updated;

  //For now, we just tie this to the IMU, log w/ each IMU:
  px4_pollfd_struct_t fds[1];
  fds[0].fd = orb_sub_quadLogger;
  fds[0].events = POLLIN;

  const unsigned POLL_TIMEOUT_ms = 50;  //We don't really use this

  thread_running = true;
  while (thread_running) {
    int poll_ret = px4_poll(fds, 1, POLL_TIMEOUT_ms);

    if (poll_ret == 0) {
      flightRec_numTimeouts++;
      //but continue to check other subscriptions
    }

    updated = false;
    orb_check(orb_sub_quadLogger, &updated);
    if (updated) {
      orb_copy(ORB_ID(hiperlab_quad_log), orb_sub_quadLogger, &qLog);

      uint8_t packetsPresent = 0;

      LogStructQuad lQuad;
      lQuad.time_ms = qLog.time_ms;
      lQuad.sensor_acc_x = qLog.sensor_acc_x;
      lQuad.sensor_acc_y = qLog.sensor_acc_y;
      lQuad.sensor_acc_z = qLog.sensor_acc_z;
      lQuad.sensor_gyro_x = qLog.sensor_gyro_x;
      lQuad.sensor_gyro_y = qLog.sensor_gyro_y;
      lQuad.sensor_gyro_z = qLog.sensor_gyro_z;
      lQuad.sensor_imu_temp = qLog.sensor_imu_temp;
      lQuad.sensor_baro_press = qLog.sensor_baro_press;
      lQuad.sensor_batt_volt = qLog.sensor_batt_volt;
      lQuad.sensor_batt_current = qLog.sensor_batt_current;
      lQuad.quad_est_pos_x = qLog.quad_est_pos_x;
      lQuad.quad_est_pos_y = qLog.quad_est_pos_y;
      lQuad.quad_est_pos_z = qLog.quad_est_pos_z;
      lQuad.quad_est_vel_x = qLog.quad_est_vel_x;
      lQuad.quad_est_vel_y = qLog.quad_est_vel_y;
      lQuad.quad_est_vel_z = qLog.quad_est_vel_z;
      lQuad.quad_est_att_1 = qLog.quad_est_att_1;
      lQuad.quad_est_att_2 = qLog.quad_est_att_2;
      lQuad.quad_est_att_3 = qLog.quad_est_att_3;
      lQuad.quad_cmd_mot_spd_0 = qLog.quad_cmd_mot_spd_0;
      lQuad.quad_cmd_mot_spd_1 = qLog.quad_cmd_mot_spd_1;
      lQuad.quad_cmd_mot_spd_2 = qLog.quad_cmd_mot_spd_2;
      lQuad.quad_cmd_mot_spd_3 = qLog.quad_cmd_mot_spd_3;
      lQuad.quad_cmd_debug_float_0 = qLog.quad_cmd_debug_float_0;
      lQuad.quad_cmd_debug_float_1 = qLog.quad_cmd_debug_float_1;
      lQuad.quad_cmd_debug_float_2 = qLog.quad_cmd_debug_float_2;
      lQuad.quad_cmd_debug_float_3 = qLog.quad_cmd_debug_float_3;
      lQuad.quad_cmd_debug_float_4 = qLog.quad_cmd_debug_float_4;
      lQuad.quad_cmd_debug_float_5 = qLog.quad_cmd_debug_float_5;
      lQuad.quad_state = qLog.quad_state;
      numWrittenQuad++;

      LogStructRadioCmd lRadio;
      if (qLog.radioCmd_is_new) {
        packetsPresent |= 0x01;
        lRadio.radioCmd_type = qLog.radioCmd_type;
        lRadio.radioCmd_flags = qLog.radioCmd_flags;
        lRadio.radioCmd_floats_0 = qLog.radioCmd_floats_0;
        lRadio.radioCmd_floats_1 = qLog.radioCmd_floats_1;
        lRadio.radioCmd_floats_2 = qLog.radioCmd_floats_2;
        lRadio.radioCmd_floats_3 = qLog.radioCmd_floats_3;
        lRadio.radioCmd_floats_4 = qLog.radioCmd_floats_4;
        lRadio.radioCmd_floats_5 = qLog.radioCmd_floats_5;
        lRadio.radioCmd_floats_6 = qLog.radioCmd_floats_6;
        lRadio.radioCmd_floats_7 = qLog.radioCmd_floats_7;
        lRadio.radioCmd_floats_8 = qLog.radioCmd_floats_8;
        lRadio.radioCmd_floats_9 = qLog.radioCmd_floats_9;
        numWrittenRadioCmd++;
      }

      LogStructUWBRequest lUWBRequest;
      if (qLog.uwb_request_is_new) {
        packetsPresent |= 0x02;
        lUWBRequest.uwb_request_id = qLog.uwb_request_id;
        numWrittenUWBRequest++;
      }

      LogStructUWBResponse lUWBResponse;
      if (qLog.uwb_range_is_new) {
        packetsPresent |= 0x04;
        lUWBResponse.uwb_responder_id = qLog.uwb_responder_id;
        lUWBResponse.uwb_responder_range = qLog.uwb_responder_range;
        numWrittenUWBResponse++;
      }

      //write to file
      {
        //hiperlab hack, unclear why we need this, but otherwise we get preempted by UWB(?) //suggests sd card not set up correctly.
        size_t sizeWritten = 0;
        size_t expectedSize = 0;
        flags = enter_critical_section();
        sizeWritten += fwrite(&packetsPresent, 1, 1, fp_log);
        expectedSize += 1;

        sizeWritten += fwrite(&lQuad, sizeof(lQuad), 1, fp_log);
        expectedSize++;

        if (packetsPresent & 0x01) {
          sizeWritten += fwrite(&lRadio, sizeof(lRadio), 1, fp_log);
          expectedSize++;
        }

        if (packetsPresent & 0x02) {
          sizeWritten += fwrite(&lUWBRequest, sizeof(lUWBRequest), 1, fp_log);
          expectedSize++;
        }

        if (packetsPresent & 0x04) {
          sizeWritten += fwrite(&lUWBResponse, sizeof(lUWBResponse), 1, fp_log);
          expectedSize++;
        }

        //done writing
        leave_critical_section(flags);

        if (sizeWritten != expectedSize) {
          thread_running = false;
          printf("[flightrecorder] Write failed on a packet [%d/%d]\n",
                 int(sizeWritten), int(expectedSize));
          printf("                 Packets present = %d\n",
                 int(packetsPresent));
          print_status();
          return -1;
        }
      }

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
  printf("Num packets recorded since last call: (total), over dt=%.3fs\n",
         double(dt));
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
