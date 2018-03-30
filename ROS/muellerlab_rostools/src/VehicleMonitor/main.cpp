#include <iostream>
#include <thread>
#include <stdint.h>

#include "ros/ros.h"
#include "std_msgs/String.h"

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/radio_command.h"
#include "muellerlab_rostools/joystick_values.h"
#include "muellerlab_rostools/telemetry.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Common/Time/Timer.hpp"
#include "Components/Logic/PanicReason.hpp"

using namespace std;
int vehicleId = 0;

unsigned volatile numMocap(0), numTelemetry(0), numJs(0), numCmd(0);

void callback_mocap(const muellerlab_rostools::mocap_output& msg) {
  //TODO FIXME: For now, we always assume the mocap is us. Mocap doesn't know about IDs yet.
  numMocap++;
}

double lastTelBattV = -1;
unsigned lastTelPanicReason = 0;
void callback_telemetry(const muellerlab_rostools::telemetry& msg) {
  numTelemetry++;
  lastTelBattV = msg.batteryVoltage;
  lastTelPanicReason = msg.panicReason;
}

void callback_joystick(const muellerlab_rostools::joystick_values& msg) {
  numJs++;
}

void callback_command(const muellerlab_rostools::radio_command& msg) {
  numCmd++;
}

int main(int argc, char **argv) {
  if (argc < 2) {
    printf("ERROR: Must specify the vehicle ID\n");
    return -1;
  }

  int const vehicleId = atol(argv[1]);
  if (vehicleId <= 0 || vehicleId > 255) {
    printf("ERROR: invalid vehicle ID\n");
    return -1;
  }

  ros::init(argc, argv, "vehicle_monitor" + std::to_string(vehicleId));

  ros::NodeHandle n;

  ros::Subscriber subMocap = n.subscribe(
      "mocap_output" + std::to_string(vehicleId), 1, callback_mocap);
  ros::Subscriber subTelemetry = n.subscribe(
      "telemetry" + std::to_string(vehicleId), 1, callback_telemetry);
  ros::Subscriber subJoystick = n.subscribe("joystick_values", 1,
                                            callback_joystick);
  ros::Subscriber subCommand = n.subscribe(
      "radio_command" + std::to_string(vehicleId), 1, callback_command);
  //Set everything up.
  HardwareTimer hwTimer;

  double const mainLoopFrequency = 1;  //Hz

  ros::AsyncSpinner spinner(0);
  spinner.start();

  ros::Rate loop_rate(mainLoopFrequency);
  cout << "ID = " << vehicleId << "  ";

  printf("\n\n");

  Timer printTimer(&hwTimer);
  unsigned loopCtr = 0;
  while (ros::ok()) {
    loopCtr++;

    //make sure it's a blank line:
    printf("\r");
    for (int i = 0; i < 80; i++) {
      printf(" ");
    }
    printf("\r");
    const char spinner[] = "|/-\\";
    printf("%c", spinner[loopCtr % 4]);

    printf("[%d] ", vehicleId);
    printf("Mocap@%3.0f, Tel@%3.0f, Js@%3.0f Cmd%3.0f[Hz]",
           (numMocap / printTimer.GetSeconds<double>()),
           (numTelemetry / printTimer.GetSeconds<double>()),
           (numJs / printTimer.GetSeconds<double>()),
           (numCmd / printTimer.GetSeconds<double>()));
    if (numTelemetry) {
      printf("|Batt@%3.1fV", lastTelBattV);
      if (lastTelPanicReason) {
        printf(
            " -- %s",
            Onboard::GetPanicReasonString(
                Onboard::PanicReason(lastTelPanicReason)));
      }
    } else {
      printf("(old:|Batt@%3.1fV", lastTelBattV);
      if (lastTelPanicReason) {
        printf(
            " -- %s",
            Onboard::GetPanicReasonString(
                Onboard::PanicReason(lastTelPanicReason)));
      }
      printf(")");
    }
    printTimer.Reset();
    fflush(stdout);

    numMocap = 0;
    numTelemetry = 0;
    numJs = 0;
    numCmd = 0;
    loop_rate.sleep();
  }

  return 0;
}
