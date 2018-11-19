/* Quadcopter app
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
#include <uORB/topics/hiperlab_quad_log.h>

#include <drivers/drv_led.h> // to turn on red LED for flight...
#include <drivers/drv_board_led.h> // to turn on red LED for flight...
__BEGIN_DECLS
extern void led_on(int led);
extern void led_off(int led);
__END_DECLS

#include "Common/Time/HardwareTimer.hpp"
#include "Components/Logic/QuadcopterLogic.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"

//For the current sensor. This is ugly, should probably be moved elsewhere.
#include <fcntl.h>
#include <stdio.h>
#include <arch/board/board.h>
#include <drivers/drv_adc.h>

int fd_adc = -1;
int const currentSensorChannel = 2;  // Pin 1 on crazyflie right header
int const voltageSensorChannel = 3;  // Pin 2 on crazyflie right header

float currentMeas(0.0f), voltageMeas(0.0f);
int GetCurrentMeasurement(void);
int GetCurrentMeasurement(void) {
  if (fd_adc <= 0) {
    return -1.0f;
  }

  adc_msg_s data[12];
  ssize_t count = read(fd_adc, data, sizeof(data));

  if (count < 0) {
    return -1;
  }
  unsigned channels = count / sizeof(data[0]);

  for (unsigned j = 0; j < channels; j++) {
    if (currentSensorChannel == data[j].am_channel) {
      currentMeas = float(data[j].am_data) * 0.02230f;  // Calibration measurement by Andrea
    }
    if (voltageSensorChannel == data[j].am_channel) {
      voltageMeas = float(data[j].am_data) * 0.0073869f;  // Claibration measurement by Nathan
    }
  }
  //didn't find the right channel!
  return 0;
}

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */
static volatile bool syslink_ready = false;

extern "C" __EXPORT int quad_main(int argc, char *argv[]);
void OnTimer(void* p);
int logicThread(int argc, char *argv[]);

const unsigned ONBOARD_FREQUENCY = 500;  //Hz

static bool verbose = false;

static HardwareTimer hwtimer;

Onboard::QuadcopterLogic logic(&hwtimer, 1.0f / float(ONBOARD_FREQUENCY));
float telemetryPeriod = 5 * (1.0f / float(ONBOARD_FREQUENCY));  // Send telemetry at 1/5 the rate of the logic
int quadType = 0;

// Measures loop time (should be 1/ONBOARD_FREQUENCY)
perf_counter_t perf_timer_obLoop = perf_alloc(PC_ELAPSED, "quad_logic_loop");
// Measures time it takes to run logic (should be significantly less than 1/ONBOARD_FREQUENCY)
perf_counter_t perf_timer_obLogic = perf_alloc(PC_ELAPSED, "quad_logic_run");

void OnTimer(void* p) {
  sem_t* _sem = (sem_t*) p;
  int svalue;
  sem_getvalue(_sem, &svalue);
  if (svalue < 0)
    sem_post(_sem);
}

static void usage() {
  printf("usage:\n");
  printf(
      "Normal operation: quad {start|stop|status|test|setVehicleId|resetPropCalib}\n");
  printf("To print ranging results, use `quad start v`\n");
  printf("\tTest modes:\n");
  printf("\t`quad test thrust 0.5` -> Test thrust = 0.5 weight\n");
  printf("\n");
  printf(
      "To change the quad type, change GetVehicleTypeFromID() in QuadcopterConstants.hpp\n");
  return;
}

//UORB STUFF
static orb_advert_t orb_pub_actuatorCmds = 0;
static orb_advert_t orb_pub_rangingRequest = 0;
static orb_advert_t orb_pub_radioSend = 0;
static orb_advert_t orb_pub_quadLog = 0;
static struct actuator_direct_s actuatorCmds;
static struct ranging_request_s rangingRequest;
static struct radio_send_s radio_send;
static struct hiperlab_quad_log_s qLog;
static int orb_sub_battery = 0;
static int orb_sub_imuAccel = 0;
static int orb_sub_imuGyro = 0;
static int orb_sub_rangingReport = 0;
static int orb_sub_radioReceived = 0;
static int orb_sub_radioSendReady = 0;

perf_counter_t pc_count_rangingRadioTimeouts(
    perf_alloc(PC_COUNT, "quad_num_ranging_radio_timeouts"));

int logicThread(int argc, char *argv[]) {
  if (!orb_pub_actuatorCmds) {
    memset(&actuatorCmds, 0, sizeof(actuatorCmds));
    orb_pub_actuatorCmds = orb_advertise(ORB_ID(actuator_direct),
                                         &actuatorCmds);
  }

  if (!orb_pub_rangingRequest) {
    memset(&rangingRequest, 0, sizeof(rangingRequest));
    orb_pub_rangingRequest = orb_advertise(ORB_ID(ranging_request),
                                           &rangingRequest);
  }

  if (!orb_pub_radioSend) {
    memset(&radio_send, 0, sizeof(radio_send));
    orb_pub_radioSend = orb_advertise(ORB_ID(radio_send), &radio_send);
  }

  if (!orb_pub_quadLog) {
    memset(&qLog, 0, sizeof(qLog));
    orb_pub_quadLog = orb_advertise(ORB_ID(hiperlab_quad_log), &qLog);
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

  //For CF current sensor:
  fd_adc = open(ADC0_DEVICE_PATH, O_RDONLY);

  if (fd_adc < 0) {
    printf("ERROR: can't open ADC device\n");
  }

  static struct hrt_call ol_tick_call;
  memset(&ol_tick_call, 0, sizeof(ol_tick_call));

  printf("Started: fast_loop...\n");

  sem_t _sem;
  sem_init(&_sem, 0, 0);

  const hrt_abstime updatePeriod = 1000000 / ONBOARD_FREQUENCY;
  hrt_call_every(&ol_tick_call, updatePeriod, updatePeriod, &OnTimer, &_sem);

  //Load the accelerometer corrections:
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

//TODO, FIXME: we hardcode the positions here!
  logic.ClearRangingTargets();
#if 1
  logic.AddRangingTargetId(102, Vec3f(0, 0, 0));
#elif 0
//mwm office:
  logic.AddRangingTargetId(101, Vec3f(-1,+1,0));
  logic.AddRangingTargetId(102, Vec3f(+1,+1,0));
  logic.AddRangingTargetId(103, Vec3f(-1,-1,0));
  logic.AddRangingTargetId(104, Vec3f(-1.190f,-0.630f,1.760f));
#else
//Lab set-up
  logic.AddRangingTargetId(101, Vec3f(-1.906, +2.980, +0.220));
  logic.AddRangingTargetId(103, Vec3f(+1.354, +3.001, +0.220));
  logic.AddRangingTargetId(104, Vec3f(+1.124, -2.710, +0.220));
  logic.AddRangingTargetId(107, Vec3f(-1.884, -2.875, +0.220));
  logic.AddRangingTargetId(105, Vec3f(-0.936, -2.979, +1.728));
#endif

  //We have a problem where the P2P ranging can sometimes
  // "forget" about a ranging request, and return to an
  // idle state without sending a ranging report. We will
  // implement an ugly hack here, to work around this is
  const unsigned RANGING_RADIO_TIMEOUT_us = 30 * 1000;  //[us] should be much longer than a typical ranging coversatio
  Timer rangingRadioTimeoutDetection_timeSinceRequest(&hwtimer);
  bool rangingRadioTimeoutDetection_areWaiting(false);

  battery_status_s batt;
  sensor_accel_s acc;
  sensor_gyro_s gyro;
  ranging_report_s rangingReport;
  radio_send_ready_s rsReady;
  bool updated;

// Telemetry
  Timer telemetryTimer(&hwtimer);  // Governs how often we send back telemetry packets
  TelemetryPacket::data_packet_t dataPacket1, dataPacket2;

  /* Check syslink_ready here since syslink publishes ready status on startup,
   but checking if the topic has been updated below will yield false */
  if (!syslink_ready) {
    memset(&rsReady, 0, sizeof(rsReady));
    orb_copy(ORB_ID(radio_send_ready), orb_sub_radioSendReady, &rsReady);
    syslink_ready = rsReady.is_ready;
  }

  const unsigned GYRO_CALIB_TIME = 2;  //[s]

  unsigned loopCounter = 0;  // for LEDs
  thread_running = true;
  while (thread_running) {

    perf_begin(perf_timer_obLoop);
    sem_wait(&_sem);
    perf_begin(perf_timer_obLogic);

    loopCounter++;

    updated = false;
    orb_check(orb_sub_battery, &updated);
    if (updated) {
      orb_copy(ORB_ID(battery_status), orb_sub_battery, &batt);
      if (quadType
          == Onboard::QuadcopterConstants::QuadcopterType::QC_TYPE_CF_LARGEQUAD) {
        GetCurrentMeasurement();
        logic.SetBatteryMeasurement(voltageMeas, currentMeas);
      } else {
        logic.SetBatteryMeasurement(batt.voltage_v, batt.current_a);
      }
    }

    updated = false;
    orb_check(orb_sub_imuAccel, &updated);
    if (updated) {
      orb_copy(ORB_ID(sensor_accel), orb_sub_imuAccel, &acc);
      logic.SetIMUMeasurementAccelerometer(
          (1 / accCorr.k.x) * (acc.x - accCorr.b.x),
          (1 / accCorr.k.y) * (acc.y - accCorr.b.y),
          (1 / accCorr.k.z) * (acc.z - accCorr.b.z));
      logic.SetIMUMeasurementTemperature(acc.temperature);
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
      rangingRadioTimeoutDetection_areWaiting = false;
      orb_copy(ORB_ID(ranging_report), orb_sub_rangingReport, &rangingReport);
      logic.SetUWBMeasurement(rangingReport.range, rangingReport.responderId,
                              rangingReport.failure);

      qLog.uwb_range_is_new = true;
      qLog.uwb_responder_id = rangingReport.responderId;
      qLog.uwb_responder_range =
          rangingReport.failure ? -2 : rangingReport.range;
      if (verbose) {
        if (!rangingReport.failure) {
          printf("%d, %.4f, ", rangingReport.responderId,
                 double(rangingReport.range));
        }
      }
    } else {
      qLog.uwb_range_is_new = false;
    }

    //P2P ranging bug workaround:
    if (rangingRadioTimeoutDetection_areWaiting) {
      if (rangingRadioTimeoutDetection_timeSinceRequest.GetMicroSeconds()
          > RANGING_RADIO_TIMEOUT_us) {
        perf_count(pc_count_rangingRadioTimeouts);
        rangingRadioTimeoutDetection_areWaiting = false;
        logic.SetUWBMeasurement(0, 0, true);  //failure!
        if (verbose) {
          printf("RANGING RADIO TIMEOUT!\n");
        }
      }
    }

    updated = false;
    orb_check(orb_sub_radioReceived, &updated);
    if (updated) {
      struct radio_received_s raw;
      memset(&raw, 0, sizeof(raw));
      orb_copy(ORB_ID(radio_received), orb_sub_radioReceived, &raw);

      RadioTypes::RadioMessageDecoded msgDecoded(raw.data);
      logic.SetRadioMessage(msgDecoded);

      qLog.radioCmd_is_new = true;
      qLog.radioCmd_type = msgDecoded.type;
      qLog.radioCmd_flags = msgDecoded.flags;
      qLog.radioCmd_floats_0 = msgDecoded.floats[0];
      qLog.radioCmd_floats_1 = msgDecoded.floats[1];
      qLog.radioCmd_floats_2 = msgDecoded.floats[2];
      qLog.radioCmd_floats_3 = msgDecoded.floats[3];
      qLog.radioCmd_floats_4 = msgDecoded.floats[4];
      qLog.radioCmd_floats_5 = msgDecoded.floats[5];
      qLog.radioCmd_floats_6 = msgDecoded.floats[6];
      qLog.radioCmd_floats_7 = msgDecoded.floats[7];
      qLog.radioCmd_floats_8 = msgDecoded.floats[8];
      qLog.radioCmd_floats_9 = msgDecoded.floats[9];
    } else {
      qLog.radioCmd_is_new = false;
    }

    logic.SetGyroCalibration(
        loopCounter < (GYRO_CALIB_TIME * ONBOARD_FREQUENCY));

    logic.Run();

    //collect outputs:
    actuatorCmds.nvalues = 4;
    for (int i = 0; i < 4; i++) {
      actuatorCmds.values[i] = logic.GetMotorSpeedCmd(i);
    }

    rangingRequest.desiredResponderId = logic.GetNextUWBRangingTarget();

    //do the uORB stuff
    bool orbErr = false;
    orbErr |= orb_publish(ORB_ID(actuator_direct), orb_pub_actuatorCmds,
                          &actuatorCmds);

    // Telemetry
    updated = false;
    orb_check(orb_sub_radioSendReady, &updated);
    if (updated) {
      memset(&rsReady, 0, sizeof(rsReady));
      orb_copy(ORB_ID(radio_send_ready), orb_sub_radioSendReady, &rsReady);
      syslink_ready = rsReady.is_ready;
    }
    if (syslink_ready and telemetryTimer.GetSeconds_f() > telemetryPeriod) {
      telemetryTimer.AdjustTimeBySeconds(-telemetryPeriod);
      // assemble the telemetry
      logic.GetTelemetryDataPackets(dataPacket1, dataPacket2);

      /* numPackets = number of packets to be grouped together in a single transmission
       For the telemetry, we send two packets. The first contains imu data (accel and gyro)
       and the second contains estimator states. Packets are grouped together to ensure that
       the uwb radio ATTEMPTS to send the whole group one after the other.
       Note: this does not ensure receival of the entire group, as individual packets can still
       get dropped. */
      radio_send.numPackets = 2;
      memset(radio_send.data1, 0, sizeof(radio_send.data1));
      memcpy(radio_send.data1, &dataPacket1,
             sizeof(TelemetryPacket::data_packet_t));
      memset(radio_send.data2, 0, sizeof(radio_send.data2));
      memcpy(radio_send.data2, &dataPacket2,
             sizeof(TelemetryPacket::data_packet_t));
      orbErr |= orb_publish(ORB_ID(radio_send), orb_pub_radioSend, &radio_send);
    }

    if (logic.ShouldStartNewUWBConversation()) {
      rangingRadioTimeoutDetection_areWaiting = true;
      rangingRadioTimeoutDetection_timeSinceRequest.Reset();
      orbErr |= orb_publish(ORB_ID(ranging_request), orb_pub_rangingRequest,
                            &rangingRequest);
      qLog.uwb_request_is_new = true;
      qLog.uwb_request_id = rangingRequest.desiredResponderId;
    } else {
      qLog.uwb_request_is_new = false;
    }

    if (logic.GetFlightState() == Onboard::QuadcopterLogic::FS_IDLE) {
      if (logic.GetAndResetShouldWriteParameters()) {
        float f0 = logic.GetPropellerCorrectionFactor(0);
        float f1 = logic.GetPropellerCorrectionFactor(1);
        float f2 = logic.GetPropellerCorrectionFactor(2);
        float f3 = logic.GetPropellerCorrectionFactor(3);

        param_set(param_find("PROPCORR_0"), &f0);
        param_set(param_find("PROPCORR_1"), &f1);
        param_set(param_find("PROPCORR_2"), &f2);
        param_set(param_find("PROPCORR_3"), &f3);
        param_save_default();
      }
    }

    //Run the LEDs:
    if (logic.GetGyroCalibration()) {
      //Turn on LED when we're calibrating
      led_on(LED_RED);
    } else {
      //tell the user about panics (as appropriate):
      switch (logic.GetFlightState()) {
        case Onboard::QuadcopterLogic::FS_KILLED: {
          int const KILLED_BLINK_FREQ = 10;  //Hz
          float const KILLED_BLINK_DUTY_CYCLE = 0.8f;  //between 0 and 1

          if ((KILLED_BLINK_FREQ * loopCounter) % ONBOARD_FREQUENCY
              < int(KILLED_BLINK_DUTY_CYCLE * ONBOARD_FREQUENCY)) {
            led_on(LED_RED);
          } else {
            led_off(LED_RED);
          }
        }
          break;

        case Onboard::QuadcopterLogic::FS_PANIC: {
          //blink out the panic code
          int const BLINK_FREQ = 2;  //[Hz]
          int const PAUSE = 2;  //periods, not sec
          int blinkPeriod = int(logic.GetFirstPanicReason()) + PAUSE;
          int curCycle = ((BLINK_FREQ * loopCounter) / ONBOARD_FREQUENCY)
              % blinkPeriod;  //in (0,1,2,3...blinkPeriod-1)
          if (curCycle < int(logic.GetFirstPanicReason())) {
            if ((BLINK_FREQ * loopCounter) % ONBOARD_FREQUENCY
                < (ONBOARD_FREQUENCY / 2)) {
              led_on(LED_RED);
            } else {
              led_off(LED_RED);
            }
          } else {
            led_off(LED_RED);
          }
        }
          break;
        default:
          led_off(LED_RED);
          break;
      }
    }

    //populate the logger:
    {
      qLog.time_ms = hwtimer.GetMicroSeconds() / 1000;
      qLog.sensor_acc_x = logic.GetAccelerometer().x;
      qLog.sensor_acc_y = logic.GetAccelerometer().y;
      qLog.sensor_acc_z = logic.GetAccelerometer().z;
      qLog.sensor_gyro_x = logic.GetRateGyroBiasCorrected().x;
      qLog.sensor_gyro_y = logic.GetRateGyroBiasCorrected().y;
      qLog.sensor_gyro_z = logic.GetRateGyroBiasCorrected().z;
      qLog.sensor_imu_temp = logic.GetIMUTemperature();
      qLog.sensor_baro_press = 0;
      qLog.sensor_batt_volt = logic.GetBatteryVoltage();
      qLog.sensor_batt_current = logic.GetBatteryCurrent();
      qLog.quad_state = logic.GetFlightState();
      Vec3f pos, vel, angVel;
      Rotationf att;
      logic.GetEstimate(pos, vel, att, angVel);
      qLog.quad_est_pos_x = pos.x;
      qLog.quad_est_pos_y = pos.y;
      qLog.quad_est_pos_z = pos.z;
      qLog.quad_est_vel_x = vel.x;
      qLog.quad_est_vel_y = vel.y;
      qLog.quad_est_vel_z = vel.z;
      Vec3f att2 = att.ToVectorPartOfQuaternion();
      qLog.quad_est_att_1 = att2.x;
      qLog.quad_est_att_2 = att2.y;
      qLog.quad_est_att_3 = att2.z;
      qLog.quad_cmd_mot_spd_0 = logic.GetMotorSpeedCmd(0);
      qLog.quad_cmd_mot_spd_1 = logic.GetMotorSpeedCmd(1);
      qLog.quad_cmd_mot_spd_2 = logic.GetMotorSpeedCmd(2);
      qLog.quad_cmd_mot_spd_3 = logic.GetMotorSpeedCmd(3);
      qLog.quad_cmd_debug_float_0 = logic.GetDebugFloats(0);
      qLog.quad_cmd_debug_float_1 = logic.GetDebugFloats(1);
      qLog.quad_cmd_debug_float_2 = logic.GetDebugFloats(2);
      qLog.quad_cmd_debug_float_3 = logic.GetDebugFloats(3);
      qLog.quad_cmd_debug_float_4 = logic.GetDebugFloats(4);
      qLog.quad_cmd_debug_float_5 = logic.GetDebugFloats(5);
      orbErr |= orb_publish(ORB_ID(hiperlab_quad_log), orb_pub_quadLog, &qLog);
    }

    if (orbErr) {
      thread_running = false;
      printf("Error publishing to uorb!\n");
      continue;
    }

    perf_end(perf_timer_obLogic);
    perf_end(perf_timer_obLoop);
  }

  hrt_cancel(&ol_tick_call);
  usleep(100);
  sem_destroy(&_sem);

  printf("Exiting: fast_loop\n");

  return 0;
}

int quad_main(int argc, char *argv[]) {

  if (argc < 2) {
    usage();
    return -1;
  }

  if (!strcmp(argv[1], "start")) {
    if (thread_running) {
      printf("Thread already running\n");
      return 0;
    }

    if (argc > 2) {
      if (!strcmp(argv[2], "v")) {
        verbose = true;
        printf("Setting to verbose mode\n");
      }
    }

    int vehId = 0;
    if (0 != param_get(param_find("VEHICLE_ID"), &vehId)) {
      printf("Failed to get param <VEHICLE_ID>\n");
      vehId = 0;
    }
    quadType = Onboard::QuadcopterConstants::GetVehicleTypeFromID(vehId);

    if (quadType == Onboard::QuadcopterConstants::QC_TYPE_INVALID) {
      printf("Invalid quad type (change vehicle ID to fix). Exiting.\n");
      return 0;
    }

    //Read the propeller correction factors:
    float propCorr0, propCorr1, propCorr2, propCorr3;
    if (0 != param_get(param_find("PROPCORR_0"), &propCorr0)) {
      printf("Failed to get param <PROPCORR_0>\n");
      vehId = 0;
    }

    if (0 != param_get(param_find("PROPCORR_1"), &propCorr1)) {
      printf("Failed to get param <PROPCORR_1>\n");
      vehId = 0;
    }

    if (0 != param_get(param_find("PROPCORR_2"), &propCorr2)) {
      printf("Failed to get param <PROPCORR_2>\n");
      vehId = 0;
    }

    if (0 != param_get(param_find("PROPCORR_3"), &propCorr3)) {
      printf("Failed to get param <PROPCORR_3>\n");
      vehId = 0;
    }
    logic.SetPropellerCorrectionFactor(propCorr0, propCorr1, propCorr2,
                                       propCorr3);

    logic.Initialise(Onboard::QuadcopterConstants::QuadcopterType(quadType),
                     vehId);

    // Set priority to 180 so that logic is higher priority than other processes
    // This allows the logic to run more consistently at 0.002s per loop
    daemon_task = px4_task_spawn_cmd("logic_quad", SCHED_DEFAULT,
    SCHED_PRIORITY_MAX - 20,
                                     4096, logicThread, (char * const *) NULL);

    printf("Started\n");
    return 0;
  }

  if (!strcmp(argv[1], "go")) {
    if (!thread_running) {
      printf("Thread not running\n");
      return 0;
    }

    int takeoffDelay = 3;
    if (argc > 2) {
      takeoffDelay = atoi(argv[2]);
    }
    printf("Will take off in %d seconds:\n", takeoffDelay);
    for (int i = 0; i < takeoffDelay; i++) {
      printf("%d\n", int(takeoffDelay - i));
      usleep(1000 * 1000);
    }
    printf("Decolage!\n");
    logic.SetGoAutonomous();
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
    if (argc < 3) {
      usage();
      return -1;
    }

    if (!strcmp(argv[2], "thrust") || !strcmp(argv[2], "t")) {
      if (argc < 4) {
        usage();
        return -1;
      }
      printf("argc=%d\n", int(argc));
      const unsigned TEST_TIME = 5;
      float thrustFrac = atof(argv[3]);
      printf("Running thrust test for %ds, @ %.3f*weight\n", TEST_TIME,
             double(thrustFrac));
      //TODO: test modes
      logic.TestMotors(true, thrustFrac);
      usleep(1 * 1000 * 1000);
      logic.PrintStatus();
      usleep((TEST_TIME - 1) * 1000 * 1000);
      logic.TestMotors(false, 0);
      return 0;
    }

    if (!strcmp(argv[2], "current")) {
      const unsigned TEST_TIME = 5;
      printf("Running current test for %ds\n", TEST_TIME);
      for (unsigned i = 0; i < 100 * TEST_TIME; i++) {
        GetCurrentMeasurement();
        printf("i = %6.3fA\n", double(currentMeas));
        printf("v = %6.3fV\n", double(voltageMeas));
        usleep(10 * 1000);
      }
      return 0;
    }
  }

  if (!strcmp(argv[1], "setVehicleId")) {
    if (argc >= 3) {
      int vehIdIn = atoi(argv[2]);
      if ((vehIdIn >= 1) && (vehIdIn <= 255)) {
        //valid argument
        printf("setting vehicle ID to %d\n", vehIdIn);

        if (param_set(param_find("VEHICLE_ID"), &vehIdIn)) {
          printf("Failed to set <VEHICLE_ID>\n");
          return -1;
        }

        // Get the quadType from the vehicle ID
        Onboard::QuadcopterConstants::QuadcopterType quadTypeIn =
            Onboard::QuadcopterConstants::GetVehicleTypeFromID(vehIdIn);
        // Get the motor type based on quadType
        int motorType = Onboard::QuadcopterConstants(quadTypeIn).motorType;

        if (param_set(param_find("MOTOR_TYPE"), &motorType)) {
          printf("Failed to set <MOTOR_TYPE>\n");
          return -1;
        }

        printf("Param set: VEHICLE_ID to %d\n", vehIdIn);
        printf("Param set: MOTOR_TYPE to %d\n", motorType);
        printf("QuadcopterType = %s\n",
               Onboard::QuadcopterConstants::GetNameString(quadTypeIn));
        printf("Now you *MUST* run `param save` to store the params\n");

        return 0;
      } else {
        printf("Invalid type\n");
      }
    } else {
      printf("Too few arguments\n");
      printf("e.g. quad vehIdIn 7\n");
      return -1;
    }
  }

  if (!strcmp(argv[1], "resetPropCalib")) {
    printf("resetting all propeller calibration factors to 1.0\n");
    float newVal = 1.0f;
    if (param_set(param_find("PROPCORR_0"), &newVal)) {
      printf("Failed to set <PROPCORR_0>\n");
    }
    if (param_set(param_find("PROPCORR_1"), &newVal)) {
      printf("Failed to set <PROPCORR_1>\n");
    }
    if (param_set(param_find("PROPCORR_2"), &newVal)) {
      printf("Failed to set <PROPCORR_2>\n");
    }
    if (param_set(param_find("PROPCORR_3"), &newVal)) {
      printf("Failed to set <PROPCORR_3>\n");
    }
    printf("Now you *MUST* run `param save` to store the params\n");
    return 0;
  }

  if (!strcmp(argv[1], "status")) {
    if (thread_running) {
      logic.PrintStatus();
    } else {
      printf("\tquad not started\n");
    }
    return 0;
  }

  printf("Unknown command\n");
  usage();
  return -1;
}
