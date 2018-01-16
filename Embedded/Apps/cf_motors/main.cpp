/* Motor driver for crazyflie
 * Super non-portable!
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <px4_config.h>
#include <px4_tasks.h>
#include <px4_posix.h>
#include <poll.h>

#include <nuttx/sched.h>

#include <systemlib/systemlib.h>
#include <systemlib/perf_counter.h>
#include <systemlib/err.h>

#include <uORB/uORB.h>

#include <pthread.h>

#include "drivers/drv_pwm_output.h"

#include <uORB/uORB.h>
#include <uORB/topics/actuator_direct.h>
#include <uORB/topics/battery_status.h>

#include <systemlib/param/param.h>

#include "Common/Time/HardwareTimer.hpp"
#include "Common/Time/Timer.hpp"
#include "Components/Logic/QuadcopterConstants.hpp"

//#include "drivers/boards/crazyflie/board_config.h"
const int TIME_SCALING = 10; // Should be TIM_SCALE from above header, but TIM_SCALE evaluates as 0 for some reason

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */

extern "C" __EXPORT int cf_motors_main(int argc, char *argv[]);
int testMotors(float desiredSpeed[4]);
int cf_motors_thread(int argc, char *argv[]);
int pwm_value_from_speed(const float speed, float battV);
void initConstants();
int armESCs(int fd);
int invert_and_scale_pwm_value(float pwmUninverted);

const unsigned LOOP_FREQUENCY = 1000;  //Hz
const uint32_t updatePeriod_us = 1000000 / LOOP_FREQUENCY;

volatile unsigned numTimeouts = 0;
volatile unsigned numCmdsReceived = 0;

static int orb_sub_actuator_direct = 0;
static int orb_sub_battery = 0;

static HardwareTimer hwtimer;

volatile float batt_v = 4.1;
float const battFiltConst = 0.01;

// Min and Max PPM widths in us
const int ESC_PERIOD_MIN = 1000;
const int ESC_PERIOD_MAX = 2000;

using namespace Onboard;

int currentQuadType = QuadcopterConstants::QC_TYPE_INVALID;

float mapConst_k_1_0[QuadcopterConstants::QC_TYPE_COUNT];
float mapConst_k_1_1[QuadcopterConstants::QC_TYPE_COUNT];
float mapConst_k_2_0[QuadcopterConstants::QC_TYPE_COUNT];
float mapConst_k_2_1[QuadcopterConstants::QC_TYPE_COUNT];
float mapConst_k_3_0[QuadcopterConstants::QC_TYPE_COUNT];
float mapConst_k_3_1[QuadcopterConstants::QC_TYPE_COUNT];

int PWM_RATE = 400; // Used for ESC control only (Hz)
float period = 1000000/PWM_RATE; // PWM period in us

void initConstants() {
  //Populate the constants:
  for (int i = 0; i < QuadcopterConstants::QC_TYPE_COUNT; i++) {
    mapConst_k_1_0[i] = 0.0f;
    mapConst_k_1_1[i] = 0.0f;
    mapConst_k_2_0[i] = 0.0f;
    mapConst_k_2_1[i] = 0.0f;
    mapConst_k_3_0[i] = 0.0f;
    mapConst_k_3_1[i] = 0.0f;
  }

  mapConst_k_1_0[QuadcopterConstants::QC_TYPE_CF_FEEDTHROUGH] = 0.0f;
  mapConst_k_1_1[QuadcopterConstants::QC_TYPE_CF_FEEDTHROUGH] = 0.0f;
  mapConst_k_2_0[QuadcopterConstants::QC_TYPE_CF_FEEDTHROUGH] = 1.0f;
  mapConst_k_2_1[QuadcopterConstants::QC_TYPE_CF_FEEDTHROUGH] = 0.0f;
  mapConst_k_3_0[QuadcopterConstants::QC_TYPE_CF_FEEDTHROUGH] = 0.0f;
  mapConst_k_3_1[QuadcopterConstants::QC_TYPE_CF_FEEDTHROUGH] = 0.0f;

  mapConst_k_1_0[QuadcopterConstants::QC_TYPE_CF_LARGEQUAD] = 0.0f;
  mapConst_k_1_1[QuadcopterConstants::QC_TYPE_CF_LARGEQUAD] = 0.0f;
  mapConst_k_2_0[QuadcopterConstants::QC_TYPE_CF_LARGEQUAD] = 1.0f;
  mapConst_k_2_1[QuadcopterConstants::QC_TYPE_CF_LARGEQUAD] = 0.0f;
  mapConst_k_3_0[QuadcopterConstants::QC_TYPE_CF_LARGEQUAD] = 0.0f;
  mapConst_k_3_1[QuadcopterConstants::QC_TYPE_CF_LARGEQUAD] = 0.0f;

  mapConst_k_1_0[QuadcopterConstants::QC_TYPE_CF_STANDARD] = -86.19993685f;
  mapConst_k_1_1[QuadcopterConstants::QC_TYPE_CF_STANDARD] = 22.87189816f;
  mapConst_k_2_0[QuadcopterConstants::QC_TYPE_CF_STANDARD] = 0.30208677f;
  mapConst_k_2_1[QuadcopterConstants::QC_TYPE_CF_STANDARD] = -0.07345602f;
  mapConst_k_3_0[QuadcopterConstants::QC_TYPE_CF_STANDARD] = -1.59346434e-05f;
  mapConst_k_3_1[QuadcopterConstants::QC_TYPE_CF_STANDARD] = 1.53209239e-05f;

  mapConst_k_1_0[QuadcopterConstants::QC_TYPE_CF_BIGMOTORSPROPS] = -379.31113434f;
  mapConst_k_1_1[QuadcopterConstants::QC_TYPE_CF_BIGMOTORSPROPS] = 84.84738207f;
  mapConst_k_2_0[QuadcopterConstants::QC_TYPE_CF_BIGMOTORSPROPS] = 0.65309704f;
  mapConst_k_2_1[QuadcopterConstants::QC_TYPE_CF_BIGMOTORSPROPS] = -0.13852527f;
  mapConst_k_3_0[QuadcopterConstants::QC_TYPE_CF_BIGMOTORSPROPS] = -1.34462353e-04f;
  mapConst_k_3_1[QuadcopterConstants::QC_TYPE_CF_BIGMOTORSPROPS] = 3.57662798e-05f;
}

static void usage() {
  printf("usage:\n");
  printf("Normal operation: cf_motors {start|stop|status}\n");
  printf(
      "\tTest operation (replace <Ni> with desired speed for the four motors [rad/s]: cf_motors test N1 N2 N3 N4\n");
  printf(
      "\t\tif you provide only one, all motors spin at same speed: cf_motors test N\n");
  printf("\n");
  printf(
      "Set the motor/quad type by calling `quad setQuadType X`, with X an integer:\n");
  return;
}

int pwm_value_from_speed(const float speed, float battV) {
  if (currentQuadType == QuadcopterConstants::QC_TYPE_CF_LARGEQUAD) {
    // Formulate signal to send to ESC

    float desPWM = 1042 + 1.458f*speed;

    if (desPWM < ESC_PERIOD_MIN) {
      desPWM = ESC_PERIOD_MIN;
    } else if (desPWM > ESC_PERIOD_MAX) {
      desPWM = ESC_PERIOD_MAX;
    }

  	// We must scale the value sent to ioctl due to the fact that the clock frequency is scaled
  	return invert_and_scale_pwm_value(desPWM);
	} else {
    float const MIN_BATT_V = 3.1f;
    float const MAX_BATT_V = 4.1f;

    if (battV < MIN_BATT_V) {
      battV = MIN_BATT_V;
    } else if (battV > MAX_BATT_V) {
      battV = MAX_BATT_V;
    }
    float const k_1 = mapConst_k_1_0[currentQuadType]
        + mapConst_k_1_1[currentQuadType] * battV;
    float const k_2 = mapConst_k_2_0[currentQuadType]
        + mapConst_k_2_1[currentQuadType] * battV;
    float const k_3 = mapConst_k_3_0[currentQuadType]
        + mapConst_k_3_1[currentQuadType] * battV;

    int outpwm = int(k_1 + (k_2 + k_3 * speed) * speed);

    int const MIN_PWM = 0;
    int const MAX_PWM = 210;
    if (outpwm < MIN_PWM) {
      return MIN_PWM;
    }
    if (outpwm > MAX_PWM) {
      return MAX_PWM;
    }
    return outpwm;
  }
}

int invert_and_scale_pwm_value(float desPWM){
  // Because a high motor signal pulls the line low, invert the signal
  // We need to do this because of the pullup resistor added in place of the CF motors
  return (int)(period - desPWM)*TIME_SCALING;
}


int armESCs(int fd) {
  // This function mimics moving throttle from 0 to full and back to 0
  // TODO: Check if leaving the motors off for a few seconds is enough to arm

  Timer t(&hwtimer);

  //Time in seconds
  const float OFF_TIME = 1.0f;
  const float RAMP_UP = OFF_TIME + 1.0f;
  const float RAMP_DOWN = RAMP_UP + 1.0f;

  const float batt_v = 0; // Satisfy pwm_value_from_speed input requirements. Probably a better way to do this.

  int pwm_val; // Given in microseconds

  printf("Starting ESC arming procedure... \n");
  while(t.GetSeconds<float>() < OFF_TIME){
    pwm_val = ESC_PERIOD_MIN; // Motors off
    for(int i=0; i < 4; i++){
      ioctl(fd, PWM_SERVO_SET(i), invert_and_scale_pwm_value(pwm_val));
    }
    usleep(updatePeriod_us);
  }

  printf("Ramping up.\n");
  while(t.GetSeconds<float>() < RAMP_UP){
    // Ramp from 1000 to 2000 i.e. from motors off to full speed
    pwm_val = ESC_PERIOD_MIN + (t.GetSeconds<float>() - OFF_TIME)/(RAMP_UP - OFF_TIME)*(ESC_PERIOD_MAX - ESC_PERIOD_MIN);
    for(int i=0; i < 4; i++){
      ioctl(fd, PWM_SERVO_SET(i), invert_and_scale_pwm_value(pwm_val));
    }
    usleep(updatePeriod_us);
  }

  printf("Ramping down.\n");
  while(t.GetSeconds<float>() < RAMP_DOWN){
    // Ramp from 2000 to 1000 i.e. from motors full speed to off
    pwm_val = ESC_PERIOD_MAX - (t.GetSeconds<float>() - RAMP_UP)/(RAMP_DOWN - RAMP_UP)*(ESC_PERIOD_MAX - ESC_PERIOD_MIN);
    for(int i=0; i < 4; i++){
      ioctl(fd, PWM_SERVO_SET(i), invert_and_scale_pwm_value(pwm_val));
    }
    usleep(updatePeriod_us);
  }

  return 0;
}

int testMotors(float desiredSpeed[4]) {
  initConstants();
  orb_sub_battery = orb_subscribe(ORB_ID(battery_status));
  printf("orb_sub_battery  = %d\n", orb_sub_battery);

  printf("sleep  = %d\n", int(updatePeriod_us));

  /* open for ioctl only */
  const char *dev = PWM_OUTPUT0_DEVICE_PATH;
  int fd = open(dev, 0);

  if (fd < 0) {
    printf("can't open %s, err = %d\n", dev, fd);
    return -1;
  }

  int ret1 = ioctl(fd, PWM_SERVO_SET_ARM_OK, 0);
  int ret2 = ioctl(fd, PWM_SERVO_ARM, 0);
  printf("Arming = %d, %d\n", ret1, ret2);

  // If using ESCs, first go through arming sequence
  if(currentQuadType == QuadcopterConstants::QC_TYPE_CF_LARGEQUAD){
    armESCs(fd);
  }

  Timer t(&hwtimer);
  const float RUN_TIME = 10.0f;
  struct battery_status_s batt;

  unsigned const printPeriod_us = 500000;
  unsigned nextPrintTime = 0;
  unsigned numBattMeas = 0;

  while (t.GetSeconds<float>() < RUN_TIME) {
    bool updated = false;
    orb_check(orb_sub_battery, &updated);
    if (updated) {
      numBattMeas++;
      orb_copy(ORB_ID(battery_status), orb_sub_battery, &batt);
      //update battery voltage estimate:
      batt_v = (1 - battFiltConst) * batt_v + battFiltConst * batt.voltage_v;
    }

    if (t.GetMicroSeconds() > nextPrintTime) {
      nextPrintTime += printPeriod_us;
      printf("batt_v = %.3f (over %d meas)\n", double(batt_v),
             int(numBattMeas));
    }

    for (int i = 0; i < 4; i++) {
      int ret = ioctl(fd, PWM_SERVO_SET(i),
                      pwm_value_from_speed(desiredSpeed[i], batt_v));

      if (ret != OK) {
        err(1, "PWM_SERVO_SET(%d) = %d (%.3f)", i,
            pwm_value_from_speed(desiredSpeed[i], batt_v),
            double(desiredSpeed[i]));
      }
    }

    usleep(updatePeriod_us);
  }

  //Make sure we exit with motors off:
  //TODO: Do we need to send a signal of 1000us instead of 0?
  for (int i = 0; i < 4; i++) {
    int ret = ioctl(fd, PWM_SERVO_SET(i), 0);

    if (ret != OK) {
      err(1, "PWM_SERVO_SET(%d)", i);
    }
  }

  ioctl(fd, PWM_SERVO_DISARM, 0);

  return 0;
}

int cf_motors_thread(int argc, char *argv[]) {
  initConstants();
  orb_sub_actuator_direct = orb_subscribe(ORB_ID(actuator_direct));
  orb_sub_battery = orb_subscribe(ORB_ID(battery_status));

  if (orb_sub_actuator_direct <= 0) {
    printf("Error in orb_sub_actuator_direct  = %d\n", orb_sub_actuator_direct);
    return -1;
  }

  printf("sleep  = %d\n", int(updatePeriod_us));

  /* open for ioctl only */
  const char *dev = PWM_OUTPUT0_DEVICE_PATH;
  int fd = open(dev, 0);

  if (fd < 0) {
    printf("can't open %s, err = %d\n", dev, fd);
    return -1;
  }

  int ret1 = ioctl(fd, PWM_SERVO_SET_ARM_OK, 0);
  int ret2 = ioctl(fd, PWM_SERVO_ARM, 0);
  printf("Arming = %d, %d\n", ret1, ret2);

  px4_pollfd_struct_t fds[2];
  fds[0].fd = orb_sub_actuator_direct;
  fds[0].events = POLLIN;

  struct battery_status_s batt;
  struct actuator_direct_s actuatorCmds;

  bool motorsOff = true;
  const unsigned MOTOR_TIMEOUT_ms = 50;  //if we don't receive a command every this often, kill motors.

  // If using ESCs, first go through arming sequence
  if(currentQuadType == QuadcopterConstants::QC_TYPE_CF_LARGEQUAD){
    armESCs(fd);
  }

  while (thread_running) {
    int poll_ret = px4_poll(fds, 1, MOTOR_TIMEOUT_ms);
    if (poll_ret == 0) {
      numTimeouts++;
      if (motorsOff) {
        //nothing to be done.
        continue;
      }
      //time-out, but motors' last command wasn't zero!
      //PANIC!
      thread_running = false;
      motorsOff = true;
      printf("Timeout panic! Killing motors\n");
      break;
    }

    if (fds[0].revents & POLLIN) {
      /* obtained data for the first file descriptor */
      /* copy sensors raw data into local buffer */

      bool updated = false;
      orb_check(orb_sub_battery, &updated);
      if (updated) {
        /* obtained data for the battery*/
        orb_copy(ORB_ID(battery_status), orb_sub_battery, &batt);
        //update battery voltage estimate:
        batt_v = (1 - battFiltConst) * batt_v + battFiltConst * batt.voltage_v;
      }

      numCmdsReceived++;
      orb_copy(ORB_ID(actuator_direct), orb_sub_actuator_direct, &actuatorCmds);
      if (actuatorCmds.nvalues == 0 && motorsOff) {
        //empty command, most likely the first we get. Skip it.
        continue;
      }
      if (actuatorCmds.nvalues != 4) {
        //Incorrect number of motors!
        err(1, "PWM: incorrect number of motors! %d", actuatorCmds.nvalues);
        thread_running = false;
        break;
      }

      for (int i = 0; i < 4; i++) {
        if (actuatorCmds.values[i] > 0) {
          motorsOff = false;
        }

        int const pwmVal = pwm_value_from_speed(actuatorCmds.values[i], batt_v);
        int ret = ioctl(fd, PWM_SERVO_SET(i), pwmVal);

        if (ret != OK) {
          err(1, "PWM_SERVO_SET(%d) = %d (%.3f)", i, pwmVal,
              double(actuatorCmds.values[i]));
        }
      }
    }

    usleep(updatePeriod_us);  //TODO THis isn't very nice, there will be jitter between logic creating motor commands, and them beign executed.
  }

  //Make sure we exit with motors off:
  for (int i = 0; i < 4; i++) {
    int ret = ioctl(fd, PWM_SERVO_SET(i), 0);

    if (ret != OK) {
      err(1, "PWM_SERVO_SET(%d)", i);
    }
  }

  ioctl(fd, PWM_SERVO_DISARM, 0);

  printf("Exiting: cf_motors_thread\n");

  return 0;
}

int cf_motors_main(int argc, char *argv[]) {
  initConstants();

  if (argc < 1) {
    usage();
    return -1;
  }

  if (!strcmp(argv[1], "test")) {
    if (thread_running) {
      printf("A thread already running\n");
      return -1;
    }

    float desSpeed[4];
    if (argc == 3) {
      for (int i = 0; i < 4; i++) {
        desSpeed[i] = atof(argv[2]);
      }
    } else if (argc == 6) {
      for (int i = 0; i < 4; i++) {
        desSpeed[i] = atof(argv[2 + i]);
      }
    } else {
      usage();
      return -1;
    }

    testMotors(desSpeed);

    usleep(100 * 1000);

    return 0;
  }

  if (!strcmp(argv[1], "start")) {
    if (thread_running) {
      printf("Thread already running\n");
      return 0;
    }

    if (0 != param_get(param_find("QUADCOPTER_TYPE"), &currentQuadType)) {
      printf("Failed to get param <QUADCOPTER_TYPE>\n");
      currentQuadType = QuadcopterConstants::QC_TYPE_INVALID;
    }

    usleep(100000);

    thread_running = true;

    daemon_task = px4_task_spawn_cmd(
        "cf_motors", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT + 5, 2000,
        cf_motors_thread,
        (argv) ? (char * const *) &argv[2] : (char * const *) NULL);

    printf("Started\n");
    return 0;
  }

  if (!strcmp(argv[1], "stop")) {
    if (!thread_running) {
      printf("Nothing to do...\n");
      return 0;
    }

    thread_running = false;

    printf("Stopped!\n");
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
      printf("\tmotors is running.\n");
      printf("\tNum timeouts = %d, num cmds = %d\n", numTimeouts,
             numCmdsReceived);
    } else {
      printf("\tmotors not started\n");
    }
    printf("\tCurrent motor type = %d\n", currentQuadType);
    printf("\tVoltage = %.3fV\n", double(batt_v));
    return 0;
  }

  usage();
  return -1;
}
