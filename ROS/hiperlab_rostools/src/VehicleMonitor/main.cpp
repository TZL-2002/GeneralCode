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
#include "Common/Misc/TerminalColors.hpp"

#include "Components/Logic/PanicReason.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"

using namespace std;
using namespace TerminalColors;
int vehicleId = 0;

unsigned volatile numMocap(0), numTelemetry(0), numJs(0), numCmd(0);

enum MsgType {
  MoCap,
  Cmd,
  Joystick,
  Telemetry,
};

void GetRateBounds(const MsgType t, float &lwr, float &upr) {
  //all in Hz
  switch (t) {
    case MoCap:
      lwr = 195;
      upr = 205;
      return;
    case Cmd:
      lwr = 45;
      upr = 55;
      return;
    case Joystick:
      lwr = 95;
      upr = 105;
      return;
    case Telemetry:
      lwr = 50;
      upr = 170;
      return;
  }
}

bool isRateOK(float in, MsgType t) {
  float lwr, upr;
  GetRateBounds(t, lwr, upr);
  if (in < lwr) {
    return false;
  }
  if (in > upr) {
    return false;
  }
  return true;
}

void callback_mocap(const hiperlab_rostools::mocap_output& msg) {
  //TODO FIXME: For now, we always assume the mocap is us. Mocap doesn't know about IDs yet.
  numMocap++;
}

double lastTelBattV = -1;
unsigned lastTelPanicReason = 0;
volatile uint8_t lastTelWarnings = 0;
void callback_telemetry(const hiperlab_rostools::telemetry& msg) {
  numTelemetry++;
  lastTelBattV = msg.batteryVoltage;
  lastTelPanicReason = msg.panicReason;
  lastTelWarnings |= msg.warnings;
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
      printf("  |ID |Mocap|Cmd|Js |Tel|Info\n");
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

    float rateMocap = numMocap / dt;
    float rateTel = numTelemetry / dt;
    float rateJS = numJs / dt;
    float rateCmd = numCmd / dt;

    bool isOK_mocap = isRateOK(rateMocap, MoCap);
    bool isOK_tel = isRateOK(rateTel, Telemetry);
    bool isOK_js = isRateOK(rateJS, Joystick);
    bool isOK_cmd = isRateOK(rateCmd, Cmd);

    bool allOK = false;
    if (isOK_mocap and isOK_tel and isOK_js and isOK_cmd) {
      allOK = true;
    }

    printf("|");
    SetTerminalColor(allOK ? GREEN : RED);
    printf("%*d", 3, vehicleId);
    ResetTerminalColor();
    printf("|");
    SetTerminalColor(isOK_mocap ? GREEN : RED);
    printf("%*d", 5, int(0.5 + rateMocap));
    ResetTerminalColor();
    printf("|");
    SetTerminalColor(isOK_cmd ? GREEN : RED);
    printf("%*d", 3, int(0.5 + rateCmd));
    ResetTerminalColor();
    printf("|");
    SetTerminalColor(isOK_js ? GREEN : RED);
    printf("%*d", 3, int(0.5 + rateJS));
    ResetTerminalColor();
    printf("|");
    SetTerminalColor(isOK_tel ? GREEN : RED);
    printf("%*d", 3, int(0.5 + rateTel));
    ResetTerminalColor();
    printf("| ");

    if (numTelemetry) {
      haveHadTel = true;
    }

    if (!haveHadTel) {
      SetTerminalColor(YELLOW);
      printf("(never had tel)");
      ResetTerminalColor();
    } else {
      if (!numTelemetry) {
        SetTerminalColor(YELLOW);
        printf("(OLD) ");
      }

      printf("Batt@%3.1fV", lastTelBattV);
      if (lastTelPanicReason) {
        printf(
            " -- %s",
            Onboard::GetPanicReasonString(
                Onboard::PanicReason(lastTelPanicReason)));
      }

      SetTerminalColor(YELLOW);
      if (lastTelWarnings & TelemetryPacket::WARN_LOW_BATT) {
        printf(" WARN_LOW_BATT");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_CMD_RATE) {
        printf(" WARN_CMD_RATE");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_UWB_RESET) {
        printf(" WARN_UWB_RESET");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_ONBOARD_CYCLE_MISSED) {
        printf(" WARN_ONBOARD_CYCLE_MISSED");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_RESERVED_5) {
        printf(" WARN_RESERVED_5");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_RESERVED_6) {
        printf(" WARN_RESERVED_6");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_RESERVED_CUSTOM_1) {
        printf(" WARN_RESERVED_CUSTOM_1");
      }
      if (lastTelWarnings & TelemetryPacket::WARN_RESERVED_CUSTOM_2) {
        printf(" WARN_RESERVED_CUSTOM_2");
      }

      ResetTerminalColor();
    }
    lastTelWarnings = 0;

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
