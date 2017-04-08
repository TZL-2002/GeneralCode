#include <stdlib.h>
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/joystick.h>

#include <mutex>
#include <thread>

#include "ros/ros.h"
#include "std_msgs/String.h"

#include "Common/Time/Timer.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Common/DataTypes/RadioTypes.hpp"
#include "muellerlab_rostools/radio_command.h"

#define JOY_DEV "/dev/input/js0"

using namespace std;
double const mainLoopFrequency = 50;  //Hz

//identified with the joystick_identification program (just compile & run that)
enum XBOX360 {
  axis_thrust = 1,
  axis_yaw = 0,
  axis_pitch = 4,
  axis_roll = 3,
  sign_thrust = -1,
  sign_yaw = +1,
  sign_pitch = -1,
  sign_roll = +1,
  button_red = 1,
  button_start = 7,
};

struct JSValues {
  float thrust, yaw, pitch, roll;
  bool buttonStart, buttonStop;
};

struct {
  mutex jsMutex;
  volatile JSValues jsValues;
} currentJS;

volatile bool shouldExit = false;

void readJSThread(int joy_fd, js_event js, int num_of_axis,
                  int num_of_buttons) {

  int *axis = (int *) calloc(num_of_axis, sizeof(int));
  char *button = (char *) calloc(num_of_buttons, sizeof(char));

  while (!shouldExit) {
    // read the joystick state
    read(joy_fd, &js, sizeof(struct js_event));

    /* see what to do with the event */
    switch (js.type & ~JS_EVENT_INIT) {
      case JS_EVENT_AXIS:
        axis[js.number] = js.value;
        break;
      case JS_EVENT_BUTTON:
        button[js.number] = js.value;
        break;
    }

    //normalize all axes to [-1,1]
    float thrust = axis[axis_thrust] / float(1 << 15) * float(sign_thrust);
    float yaw = axis[axis_yaw] / float(1 << 15) * float(sign_yaw);
    float pitch = axis[axis_pitch] / float(1 << 15) * float(sign_pitch);
    float roll = axis[axis_roll] / float(1 << 15) * float(sign_roll);

    bool buttonStart = button[button_start];
    bool buttonStop = button[button_red];
    //Copy the values:
    {
      std::lock_guard<std::mutex> guard(currentJS.jsMutex);
      currentJS.jsValues.thrust = thrust;
      currentJS.jsValues.yaw = yaw;
      currentJS.jsValues.pitch = pitch;
      currentJS.jsValues.roll = roll;
      currentJS.jsValues.buttonStart = buttonStart;
      currentJS.jsValues.buttonStop = buttonStop;
    }

  }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "joystick_controller");

  ros::NodeHandle n;
  ros::Publisher pubCmd = n.advertise<muellerlab_rostools::radio_command>(
      "radio_command", 1000);

  unsigned const vehicleId = 1;
  int joy_fd, num_of_axis = 0, num_of_buttons = 0, x;
  char name_of_joystick[80];
  struct js_event js;

  if ((joy_fd = open( JOY_DEV, O_RDONLY)) == -1) {
    printf("Couldn't open joystick, exiting!\n");
    return -1;
  }

  ioctl(joy_fd, JSIOCGAXES, &num_of_axis);
  ioctl(joy_fd, JSIOCGBUTTONS, &num_of_buttons);
  ioctl(joy_fd, JSIOCGNAME(80), &name_of_joystick);

  printf("Joystick detected: %s\n\t%d axis\n\t%d buttons\n\n", name_of_joystick,
         num_of_axis, num_of_buttons);

  fcntl(joy_fd, F_SETFL, O_NONBLOCK); /* use non-blocking mode */

//  readJSThread(int joy_fd, js_event js, int num_of_axis,
//                  int num_of_buttons) {
  thread threadJS(readJSThread, joy_fd, js, num_of_axis, num_of_buttons);

  ros::Rate loop_rate(mainLoopFrequency);
  Timer tPrint(new HardwareTimer);
  double printPeriod = 0.1;
  while (ros::ok()) {
    //normalize all axes to [-1,1]

    //get the latest JS values:
    float thrust, yaw, pitch, roll;
    bool buttonStart, buttonStop;
    {
      std::lock_guard<std::mutex> guard(currentJS.jsMutex);
      thrust = currentJS.jsValues.thrust;
      yaw = currentJS.jsValues.yaw;
      pitch = currentJS.jsValues.pitch;
      roll = currentJS.jsValues.roll;
      buttonStart = currentJS.jsValues.buttonStart;
      buttonStop = currentJS.jsValues.buttonStop;
    }

    if (tPrint.GetSeconds<double>() > printPeriod) {
      tPrint.Reset();
      printf("T = %.3f, Y=%.3f, P=%.3f, R=%.3f, Start = %d, Stop = %d\n",
             thrust, yaw, pitch, roll, buttonStart, buttonStop);
    }

    //Publish the commands:
    muellerlab_rostools::radio_command cmdMsg;
    cmdMsg.header.stamp = ros::Time::now();
    cmdMsg.vehicleID = vehicleId;
    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

    if (buttonStop) {
      RadioTypes::RadioMessageDecoded::CreateKillOneCommand(vehicleId, 0,
                                                            rawMsg);
    } else {
      RadioTypes::RadioMessageDecoded::CreateJoystickCommand(vehicleId, 0,
                                                             thrust, yaw, pitch,
                                                             roll, rawMsg);
      for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE;
          i++) {
        cmdMsg.raw[i] = rawMsg[i];
      }
      cmdMsg.debugvals[0] = float(thrust);
      cmdMsg.debugvals[1] = float(yaw);
      cmdMsg.debugvals[2] = float(pitch);
      cmdMsg.debugvals[3] = float(roll);
    }
    pubCmd.publish(cmdMsg);
    loop_rate.sleep();
  }

  printf("Ending JS thread\n");
  shouldExit = true;
  threadJS.join();
  printf("Done.");

  close(joy_fd);
  return 0;
}
