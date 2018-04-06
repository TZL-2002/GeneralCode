#pragma once

#include <iostream>
#include <stdint.h>

#include "ros/ros.h"
#include "std_msgs/String.h"

#include "hiperlab_rostools/mocap_output.h"
#include "hiperlab_rostools/radio_command.h"
#include "hiperlab_rostools/joystick_values.h"
#include "hiperlab_rostools/telemetry.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/Timer.hpp"
#include "Common/Misc/TerminalColors.hpp"

#include "Components/Logic/PanicReason.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"

class VehicleMonitor {
  enum MsgType {
    MoCap,
    Cmd,
    Joystick,
    Telemetry,
  };

 public:
  VehicleMonitor(int id, ros::NodeHandle &n);

  static void PrintTitles();

  void RunAndPrint(double dt);

 private:
  static void GetRateBounds(const MsgType t, float &lwr, float &upr);
  static bool isRateOK(float in, MsgType t);

  void CallbackMocap(const hiperlab_rostools::mocap_output& msg);
  void CallbackTelemetry(const hiperlab_rostools::telemetry& msg);
  void CallbackJoystick(const hiperlab_rostools::joystick_values& msg);
  void CallbackCommand(const hiperlab_rostools::radio_command& msg);

  std::shared_ptr<ros::Subscriber> _subMocap, _subTel, _subJS, _subCmd;

  unsigned volatile _numMocap, _numTelemetry, _numJs, _numCmd;
  int _id;
  double _lastTelBattV;
  unsigned _lastTelPanicReason;
  volatile uint8_t _lastTelWarnings;
};
