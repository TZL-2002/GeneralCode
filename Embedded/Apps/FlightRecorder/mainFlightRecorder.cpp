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

int32_t vehId = 0;

//helper for logging
template<typename D_TYPE, unsigned BUFF_SIZE = 3> class LogType {
 public:
  LogType(uint8_t typeID) {
    _typeID = typeID;
    _buffLength = 0;
    _recentCount = 0;
  }

  bool AddElement(D_TYPE elIn) {
    if (IsFull()) {
      return true;
    }
    _recentCount++;
    _buff[_buffLength] = elIn;
    _buffLength++;
    return IsFull();
  }

  bool WriteBufferToFile(FILE* fp) {
    size_t sizeWritten = 0;
    sizeWritten += fwrite(&_typeID, 1, 1, fp);
    sizeWritten += fwrite(&_buffLength, 1, 1, fp);
    sizeWritten += fwrite(_buff, sizeof(D_TYPE), _buffLength, fp);
    bool success = sizeWritten == (_buffLength + 2);
    _buffLength = 0;
    return success;

  }

  unsigned GetAndResetCounter(void) {
    unsigned tmp = _recentCount;
    _recentCount = 0;
    return tmp;
  }

 private:
  inline bool IsFull(void) {
    return _buffLength == BUFF_SIZE;
  }

  D_TYPE _buff[BUFF_SIZE];
  unsigned _buffLength;
  unsigned _recentCount;
  unsigned _typeID;
};

struct LogStruct_imu {
  uint64_t time;
  float acc_x;
  float acc_y;
  float acc_z;
  float gyro_x;
  float gyro_y;
  float gyro_z;
};

LogType<LogStruct_imu, 5> log_imu(1);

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
    orb_sub_actuatorCmds = orb_subscribe(ORB_ID(actuator_direct));
  }

  if (!orb_sub_rangingRequest) {
    orb_sub_rangingRequest = orb_subscribe(ORB_ID(ranging_request));
  }

  if (!orb_sub_radioSend) {
    orb_sub_radioSend = orb_subscribe(ORB_ID(radio_send));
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

  battery_status_s batt;
  sensor_accel_s acc;
  sensor_gyro_s gyro;
  ranging_report_s rangingReport;
  bool updated;

  //For now, we just tie this to the IMU, log w/ each IMU:
  px4_pollfd_struct_t fds[1];
  fds[0].fd = orb_sub_imuAccel;
  fds[0].events = POLLIN;

  const unsigned IMU_POLL_TIMEOUT_ms = 50;  //We don't really use this

  thread_running = true;
  while (thread_running) {
    int poll_ret = px4_poll(fds, 1, IMU_POLL_TIMEOUT_ms);

    if (poll_ret == 0) {
      flightRec_numTimeouts++;
      //but continue to check other subscriptions
    }

    bool shouldWriteToFile = false;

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
      LogStruct_imu l;
      l.time = t;
      l.acc_x = acc.x;
      l.acc_y = acc.y;
      l.acc_z = acc.z;
      l.gyro_x = gyro.x;
      l.gyro_y = gyro.y;
      l.gyro_z = gyro.z;

      shouldWriteToFile |= log_imu.AddElement(l);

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

    //write to file, if needed
    if (shouldWriteToFile) {
      bool allWriteSuccess = true;
      //hiperlab hack, unclear why we need this, but otherwise we get preempted by UWB(?) //suggests sd card not set up correctly.
      flags = enter_critical_section();
      allWriteSuccess &= log_imu.WriteBufferToFile(fp_log);
      leave_critical_section(flags);
      if (!allWriteSuccess) {
        thread_running = false;
        printf("[flightrecorder] Write failed on a packet\n");
        print_status();
        return -1;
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
  unsigned n;
  n = log_imu.GetAndResetCounter();
  printf("\tIMU \t%d @ %fHz\n", n, double(n / dt));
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
