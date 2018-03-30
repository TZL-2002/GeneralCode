#include <iostream>
#include <thread>
#include <stdint.h>

#include "ros/ros.h"
#include "std_msgs/String.h"

#include "hiperlab_rostools/mocap_output.h"
#include "hiperlab_rostools/radio_command.h"
#include "hiperlab_rostools/joystick_values.h"
#include "hiperlab_rostools/telemetry.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Common/Time/Timer.hpp"
#include "Components/Logic/PanicReason.hpp"

using namespace std;
int vehicleId = 0;

unsigned volatile numMocap(0), numTelemetry(0), numJs(0), numCmd(0);

void callback_mocap(const hiperlab_rostools::mocap_output& msg) {
  //TODO FIXME: For now, we always assume the mocap is us. Mocap doesn't know about IDs yet.
  numMocap++;
}

double lastTelBattV = -1;
unsigned lastTelPanicReason = 0;
void callback_telemetry(const hiperlab_rostools::telemetry& msg) {
  numTelemetry++;
  lastTelBattV = msg.batteryVoltage;
  lastTelPanicReason = msg.panicReason;
}

void callback_joystick(const hiperlab_rostools::joystick_values& msg) {
  numJs++;
}

void callback_command(const hiperlab_rostools::radio_command& msg) {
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

  unsigned countPrintTitle = 100;
  const unsigned titlePrintPeriod = 10;

  bool haveHadTel = false;

  while (ros::ok()) {
    loopCtr++;

    countPrintTitle++;
    if (countPrintTitle > titlePrintPeriod) {
      countPrintTitle = 0;
      for (int i = 0; i < 20; i++) {
        printf("\n");
      }
      printf("  all rates in [Hz]\n");
      //      12345678901234567890123456789012345678901234567890
      //         123 12345 123 123 123
      printf("  +---+-----+---+---+---+------------------------\n");
      printf("  |ID |Mocap|Tel|Js |Cmd|Info\n");
      printf("  +---+-----+---+---+---+------------------------\n");
      fflush(stdout);
    }

    //make sure it's a blank line:
    printf("\r");
    for (int i = 0; i < 50; i++) {
      printf(" ");
    }
    printf("\r");
    const char spinner[] = "|/-\\";
    printf("%c ", spinner[loopCtr % 4]);

    double dt = printTimer.GetSeconds<double>();

    printf("|%*d", 3, vehicleId);
    printf("|%*d", 5, int(0.5 + numMocap / dt));
    printf("|%*d", 3, int(0.5 + numTelemetry / dt));
    printf("|%*d", 3, int(0.5 + numJs / dt));
    printf("|%*d", 3, int(0.5 + numCmd / dt));
    printf("| ");

    if (numTelemetry) {
      haveHadTel = true;
    }

    if (!haveHadTel) {
      printf("(never had tel)");
    } else {
      if (!numTelemetry) {
        printf("(OLD) ");
      }

      printf("Batt@%3.1fV", lastTelBattV);
      if (lastTelPanicReason) {
        printf(
            " -- %s",
            Onboard::GetPanicReasonString(
                Onboard::PanicReason(lastTelPanicReason)));
      }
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
