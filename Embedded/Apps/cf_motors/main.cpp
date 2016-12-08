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

#include "Common/Time/HardwareTimer.hpp"
#include "Common/Time/Timer.hpp"

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */

extern "C" __EXPORT int cf_motors_main(int argc, char *argv[]);
int testMotors(float desiredSpeed[4]);
int cf_motors_thread(int argc, char *argv[]);
int pwm_value_from_speed(const float speed);

const unsigned LOOP_FREQUENCY = 1000;  //Hz

volatile unsigned numTimeouts = 0;
volatile unsigned numCmdsReceived = 0;

int sub_fd_actuator_direct = 0;

static HardwareTimer hwtimer;

static void usage() {
  printf("usage:\n");
  printf("Normal operation: cf_motors {start|stop|status}\n");
  printf(
      "\tTest operation (replace <Ni> with desired speed for the four motors [rad/s]: cf_motors test N1 N2 N3 N4\n");
  printf(
      "\t\tif you provide only one, all motors spin at same speed: cf_motors test N\n");
  printf("\n");
  return;
}

int pwm_value_from_speed(const float speed) {
  float a = 0.0000308308f;
  float b = 0.0294691f;
  float c = 0.1328989f;
  float d = -84.1167988f;

  int outpwm;
  if (speed < 1385.39f) {  //rad/s
    outpwm = int(a * speed * speed + b * speed);
  } else {
    outpwm = int(c * speed + d);
  }

  //MWM: empirical, seems that you get an error for PWM values greater than 2100:
  int const PWM_MAX = 2100;
  int const PWM_MIN = 0;

  if (outpwm > PWM_MAX) {
    return PWM_MAX;
  }
  if (outpwm < PWM_MIN) {
    return PWM_MIN;
  }
  return outpwm;
}

int testMotors(float desiredSpeed[4]) {
  const uint32_t updatePeriod_us = 1000000 / LOOP_FREQUENCY;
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

  Timer t(&hwtimer);
  const float RUN_TIME = 5.0f;

  while (t.GetSeconds<float>() < RUN_TIME) {
    for (int i = 0; i < 4; i++) {
      int ret = ioctl(fd, PWM_SERVO_SET(i), pwm_value_from_speed(desiredSpeed[i]));

      if (ret != OK) {
        err(1, "PWM_SERVO_SET(%d) = %d (%.3f)", i, pwm_value_from_speed(desiredSpeed[i]),
            double(desiredSpeed[i]));
      }
    }

    //TODO outputs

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

  return 0;
}

int cf_motors_thread(int argc, char *argv[]) {
  if (!sub_fd_actuator_direct) {
    sub_fd_actuator_direct = orb_subscribe(ORB_ID(actuator_direct));
  }

  if (sub_fd_actuator_direct <= 0) {
    printf("Error in sub_fd_actuator_direct  = %d\n", sub_fd_actuator_direct);
    return -1;
  }

  const uint32_t updatePeriod_us = 1000000 / LOOP_FREQUENCY;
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

  px4_pollfd_struct_t fds[1];
  fds[0].fd = sub_fd_actuator_direct;
  fds[0].events = POLLIN;

  struct actuator_direct_s actuatorCmds;

  bool motorsOff = true;
  const unsigned MOTOR_TIMEOUT_ms = 50;  //if we don't receive a command every this often, kill motors.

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
      numCmdsReceived++;
      orb_copy(ORB_ID(actuator_direct), sub_fd_actuator_direct, &actuatorCmds);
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

        int const pwmVal = pwm_value_from_speed(actuatorCmds.values[i]);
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
      for(int i=0; i<4; i++){
        desSpeed[i] = atof(argv[2]);
      }
    }else if (argc == 6) {
      for(int i=0; i<4; i++){
        desSpeed[i] = atof(argv[2+i]);
      }
    }
    else{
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
    return 0;
  }

  usage();
  return -1;
}
