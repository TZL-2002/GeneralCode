#include <iostream>
#include <thread>

#include "ros/ros.h"

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/estimator_output.h"
#include "muellerlab_rostools/radio_command.h"
#include "muellerlab_rostools/joystick_values.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/QuadcopterController.hpp"
#include "Components/Offboard/SafetyNet.hpp"

using namespace Offboard;
using namespace std;

shared_ptr<MocapStateEstimator> est;

//Definitions:
double const mainLoopFrequency = 50;  //Hz
double const systemLatencyTime = 30e-3;  // latency in measurements & commands[s]

bool useJoystick = true;

enum FlightStage {
  StageWaitForEstimatorInit,
  StageWaitForJoysticStart,
  StageTakeoff,
  StageFlight,
  StageLanding,
  StageComplete,
  StageEmergency,
};

void callback_estimator(const muellerlab_rostools::mocap_output& msg) {
  //TODO FIXME: For now, we always assume the mocap is us. Mocap doesn't know about IDs yet.
//  if (est->GetID() == msg.vehicleID) {
  est->UpdateWithMeasurement(
      Vec3d(msg.posx, msg.posy, msg.posz),
      Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
//  }
}

bool volatile jsButtonStart = false;
bool volatile jsButtonStop = false;
void callback_joystick(const muellerlab_rostools::joystick_values& msg) {
  jsButtonStart = msg.buttonStart > 0;
  jsButtonStop = msg.buttonRed > 0;
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "quad_mocap_rates_control");

  if (argc < 2) {
    printf("ERROR: Must specify the vehicle ID\n");
    return -1;
  }

  int vehicleId = atol(argv[1]);
  if (vehicleId <= 0 || vehicleId > 255) {
    printf("ERROR: invalid vehicle ID\n");
    return -1;
  }

  for (int i = 2; i < argc; i++) {
    if (!strcmp(argv[i], "--no-js")) {
      printf("Disabling joystick use.\n");
      useJoystick = false;
    }
  }

  ros::NodeHandle n;
  ros::Subscriber subMocap = n.subscribe("mocap_output", 1000,
                                         callback_estimator);
  ros::Subscriber subJoystick = n.subscribe("joystick_values", 1000,
                                            callback_joystick);
  ros::Publisher pubEstimate = n
      .advertise<muellerlab_rostools::estimator_output>("estimator", 1000);
  ros::Publisher pubCmd = n.advertise<muellerlab_rostools::radio_command>(
      "radio_command", 1000);

  //Set everything up.
  HardwareTimer timer;

  est.reset(new MocapStateEstimator(&timer, vehicleId, systemLatencyTime));
  QuadcopterController ctrl;
  SafetyNet safetyNet;

  Vec3d desiredPosition(0, 0, 2.0);
  double desiredYawAngle = 0 * M_PI / 180.0;

  cout << "Desired position setpoint = <" << desiredPosition.x << ","
       << desiredPosition.y << "," << desiredPosition.z << ">\n";

//  if (useJoystick) {
//    cout
//        << "Waiting for Joystick start command. Run with argument `--no-js` to disable. \n";
//    while (ros::ok()) {
//      if (jsButtonStart) {
//        break;
//      }
//      ros::spinOnce();
//      std::this_thread::sleep_for(std::chrono::milliseconds(50));
//    }
//  }

//  while (ros::ok()) {
//    if (est->GetIsInitialized()) {
//      break;
//    } else {
//      //don't try to run a controller without a proper estimate!
//      ros::spinOnce();
//      std::this_thread::sleep_for(std::chrono::milliseconds(50));
//    }
//  }

  int const STARTUP_TIME = 1;
  cout << "Estimator initialized, continuing. Now sending " << STARTUP_TIME
       << "s worth of `idle` commands.\n";

  Timer t2(&timer);
  ros::Rate loop_rate(mainLoopFrequency);

  Timer emergencyTimer(&timer);
  double const EMERGENCY_BUTTON_PERIOD = 0.5;  //if you hold the land button down, it triggers an emergency.

  while (t2.GetSeconds<double>() < STARTUP_TIME) {
    ros::spinOnce();

    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
    muellerlab_rostools::radio_command cmdMsg;
    cmdMsg.header.stamp = ros::Time::now();
    cmdMsg.vehicleID = vehicleId;
    RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId, 0, rawMsg);
    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg.raw[i] = rawMsg[i];
    }
    cmdMsg.debugvals[0] = 0;
    cmdMsg.debugvals[1] = 0;
    cmdMsg.debugvals[2] = 0;
    cmdMsg.debugvals[3] = 0;
    pubCmd.publish(cmdMsg);

    loop_rate.sleep();
  }

  cout << "Done. Starting main controller.\n";

  bool firstPanic = true;

  FlightStage flightStage = StageWaitForEstimatorInit;
  FlightStage lastFlightStage = StageComplete;
  Timer stageTimer(&timer);  //keep track of time we've been in current stage
  Vec3d initPosition;
  bool shouldQuit = false;

  while (ros::ok() && !shouldQuit) {
    ros::spinOnce();

    //Publish estimator data:
    muellerlab_rostools::estimator_output estOutMsg;
    estOutMsg.header.stamp = ros::Time::now();
    estOutMsg.vehicleID = est->GetID();

    MocapStateEstimator::MocapEstimatedState estState = est->GetPrediction(
        systemLatencyTime);
    safetyNet.UpdateWithEstimator(estState,
                                  est->GetTimeSinceLastGoodMeasurement());

    estOutMsg.posx = estState.pos.x;
    estOutMsg.posy = estState.pos.y;
    estOutMsg.posz = estState.pos.z;

    estOutMsg.velx = estState.vel.x;
    estOutMsg.vely = estState.vel.y;
    estOutMsg.velz = estState.vel.z;

    estOutMsg.attq0 = estState.att[0];
    estOutMsg.attq1 = estState.att[1];
    estOutMsg.attq2 = estState.att[2];
    estOutMsg.attq3 = estState.att[3];

    estOutMsg.attyaw = estState.att.ToEulerYPR().x;
    estOutMsg.attpitch = estState.att.ToEulerYPR().y;
    estOutMsg.attroll = estState.att.ToEulerYPR().z;

    estOutMsg.angvelx = estState.angVel.x;
    estOutMsg.angvely = estState.angVel.y;
    estOutMsg.angvelz = estState.angVel.z;

    pubEstimate.publish(estOutMsg);

    if (!jsButtonStop) {
      emergencyTimer.Reset();
    }

    if (emergencyTimer.GetSeconds<double>() > EMERGENCY_BUTTON_PERIOD) {
      printf("Panic button!\n");
      safetyNet.SetUnsafe();
    }

    muellerlab_rostools::radio_command cmdMsg;
    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

    //use this to detect a change in the state machine
    bool stageChange = flightStage != lastFlightStage;
    lastFlightStage = flightStage;
    if (stageChange) {
      stageTimer.Reset();
    }

    switch (flightStage) {
      case StageWaitForEstimatorInit:
        if (stageChange) {
          cout << "Waiting for estimator initialization, id = [" << est->GetID()
               << "]...\n";
        }

        if (est->GetIsInitialized()) {
          printf("Estimator initialized.");
          if (useJoystick) {
            flightStage = StageWaitForJoysticStart;
          } else {
            flightStage = StageTakeoff;
          }
        }
        //don't send anything in this state.
        break;

      case StageWaitForJoysticStart:
        if (stageChange) {
          cout
              << "Waiting for Joystick start command. Run with argument `--no-js` to disable. \n";
        }

        if (!safetyNet.GetIsSafe()) {
          flightStage = StageEmergency;
        }

        if (jsButtonStart) {
          flightStage = StageTakeoff;
        }

        cmdMsg.header.stamp = ros::Time::now();
        cmdMsg.vehicleID = vehicleId;

        RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId, 0,
                                                           rawMsg);

        cmdMsg.debugtype = RadioTypes::idleCommand;
        break;

      case StageTakeoff:
        if (stageChange) {
          cout << "Taking off\n";
          initPosition = estState.pos;
        }

        if (!safetyNet.GetIsSafe()) {
          flightStage = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          double const takeOffTime = 2.0;  //[s]
          double frac = stageTimer.GetSeconds<double>() / takeOffTime;
          if (frac >= 1.0) {
            flightStage = StageFlight;
            frac = 1.0;
          }
          Vec3d cmdPos = (1-frac) * initPosition + frac * desiredPosition;
          ctrl.Run(estState.pos, estState.vel, estState.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est->SetPredictedValues(
              cmdAngVel,
              (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          cmdMsg.header.stamp = ros::Time::now();
          cmdMsg.vehicleID = vehicleId;
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg);
          cmdMsg.debugvals[0] = float(cmdThrust);
          cmdMsg.debugvals[1] = float(cmdAngVel.x);
          cmdMsg.debugvals[2] = float(cmdAngVel.y);
          cmdMsg.debugvals[3] = float(cmdAngVel.z);
          cmdMsg.debugtype = RadioTypes::externalRatesCmd;

        }
        break;

      case StageFlight:
        if (stageChange) {
          cout << "Entering flight stage\n";
        }

        if (!safetyNet.GetIsSafe()) {
          flightStage = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          ctrl.Run(estState.pos, estState.vel, estState.att, desiredPosition,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est->SetPredictedValues(
              cmdAngVel,
              (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          cmdMsg.header.stamp = ros::Time::now();
          cmdMsg.vehicleID = vehicleId;
          uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg);
          cmdMsg.debugvals[0] = float(cmdThrust);
          cmdMsg.debugvals[1] = float(cmdAngVel.x);
          cmdMsg.debugvals[2] = float(cmdAngVel.y);
          cmdMsg.debugvals[3] = float(cmdAngVel.z);
          cmdMsg.debugtype = RadioTypes::externalRatesCmd;

        }

        if (jsButtonStop) {
          flightStage = StageLanding;
        }
        break;

      case StageLanding:
        if (stageChange) {
          cout << "Starting landing.\n";
        }

        if (!safetyNet.GetIsSafe()) {
          flightStage = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          double const LANDING_SPEED = 0.5;  //m/s
          Vec3d cmdPos = desiredPosition
              + stageTimer.GetSeconds<double>() * Vec3d(0, 0, -LANDING_SPEED);
          if (cmdPos.z < 0) {
            flightStage = StageComplete;
          }

          ctrl.Run(estState.pos, estState.vel, estState.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est->SetPredictedValues(
              cmdAngVel,
              (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          cmdMsg.header.stamp = ros::Time::now();
          cmdMsg.vehicleID = vehicleId;
          uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg);
          cmdMsg.debugvals[0] = float(cmdThrust);
          cmdMsg.debugvals[1] = float(cmdAngVel.x);
          cmdMsg.debugvals[2] = float(cmdAngVel.y);
          cmdMsg.debugvals[3] = float(cmdAngVel.z);
          cmdMsg.debugtype = RadioTypes::externalRatesCmd;

        }
        break;

      case StageComplete:
        if (stageChange) {
          cout << "Landing complete. Idling.\n";
        }

        {
          est->SetPredictedValues(Vec3d(0, 0, 0), Vec3d(0, 0, 0));

          //Publish the commands:
          cmdMsg.header.stamp = ros::Time::now();
          cmdMsg.vehicleID = vehicleId;
          uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId, 0,
                                                             rawMsg);

          cmdMsg.debugtype = RadioTypes::idleCommand;
        }
        if(stageTimer.GetSeconds<double>() > 1.0){
          cout << "Exiting.";
          shouldQuit = true;
        }
        break;

      default:
      case StageEmergency:
        if (stageChange) {
          cout << "Emergency stage! Safety net = <"
               << safetyNet.GetStatusString() << ">.\n";
        }

        RadioTypes::RadioMessageDecoded::CreateKillOneCommand(vehicleId, 0,
                                                              rawMsg);
        cmdMsg.debugtype = RadioTypes::emergencyKillOne;
        break;

    }

    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg.raw[i] = rawMsg[i];
    }
    pubCmd.publish(cmdMsg);

    loop_rate.sleep();
  }

  return 0;
}
