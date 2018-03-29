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

Vec3d desiredPosition(0.0, 0, 1.5);

double const RECOVER_DESCENT_SPEED = 0.5;
double const RECOVERY_TIME = 4.0;  // [s]
double const RECOVERY_HEIGHT = 3.0;  // [m]
double const THROWN_DETECTION_HEIGHT = 2.0;  // [m]

enum FlightStage {
  StageWaitForEstimatorInit,
  StageWaitForJoysticStart,
  StageWaitForThrow,
  StageDisturbanceRecover,
  StageDisturbanceReturn,
  StageLanding,
  StageComplete,
  StageEmergency,
};

void callback_estimator(const muellerlab_rostools::mocap_output& msg) {

  if (est->GetID() == msg.vehicleID) {
    est->UpdateWithMeasurement(
        Vec3d(msg.posx, msg.posy, msg.posz),
        Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
  }
}

bool volatile jsButtonStart = false;
bool volatile jsButtonStop = false;
void callback_joystick(const muellerlab_rostools::joystick_values& msg) {
  jsButtonStart = msg.buttonStart > 0;
  jsButtonStop = msg.buttonRed > 0;
}

void rosThreadFn() {
  // We run this function as a separate thread, allows us to continuously service any subscribers.
  ros::spin();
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

  ros::init(argc, argv, "quad_mocap_rates_control" + std::to_string(vehicleId));

  bool useJoystick = true;
  for (int i = 2; i < argc; i++) {
    if (!strcmp(argv[i], "--no-js")) {
      printf("Disabling joystick use.\n");
      useJoystick = false;
    }
  }

  ros::NodeHandle n;
  ros::Subscriber subMocap = n.subscribe(
      "mocap_output" + std::to_string(vehicleId), 1, callback_estimator);
  ros::Subscriber subJoystick = n.subscribe("joystick_values", 1,
                                            callback_joystick);
  ros::Publisher pubEstimate = n
      .advertise<muellerlab_rostools::estimator_output>(
      "estimator" + std::to_string(vehicleId), 1);
  ros::Publisher pubCmd = n.advertise<muellerlab_rostools::radio_command>(
      "radio_command" + std::to_string(vehicleId), 1);

  //Set everything up.
  HardwareTimer timer;

  est.reset(new MocapStateEstimator(&timer, vehicleId, systemLatencyTime));
  QuadcopterController ctrl;
  printf("Note that this program sets custom control params!\n");
  ctrl.SetParameters(2.0, 0.707,  //posctrl
                     0.2, 1,  //att ctrl
                     0.2 * 9.81, 1.75 * 9.81);  //min, max thrust
  SafetyNet safetyNet;
  safetyNet.SetSafeCorners(Vec3d(-4, -4, -0.5), Vec3d(4, 4, 7), 1);

  double desiredYawAngle = 0 * M_PI / 180.0;

  cout << "Desired position setpoint = <" << desiredPosition.x << ","
       << desiredPosition.y << "," << desiredPosition.z << ">\n";

  ros::Rate loop_rate(mainLoopFrequency);

  Timer emergencyTimer(&timer);
  double const EMERGENCY_BUTTON_PERIOD = 0.5;  //if you hold the land button down, it triggers an emergency.

  cout << "Starting main controller.\n";

  thread rosThread(rosThreadFn);

  bool firstPanic = true;

  FlightStage flightStage = StageWaitForEstimatorInit;
  FlightStage lastFlightStage = StageComplete;
  Timer stageTimer(&timer);  //keep track of time we've been in current stage
  Vec3d initPosition;
  bool shouldQuit = false;

  Rotationf errAtt;

  while (ros::ok() && !shouldQuit) {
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
            flightStage = StageWaitForThrow;
          }
        }
        //don't send anything in this state.
        break;

      case StageWaitForJoysticStart:
        if (stageChange) {
          cout
              << "Waiting for Joystick start command. Run with argument `--no-js` to disable. \n";
        }

        if (jsButtonStart) {
          if (!safetyNet.GetIsSafe()) {
            //Don't take off if unsafe!
            flightStage = StageEmergency;
          } else {
            flightStage = StageWaitForThrow;
          }
        }

        RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId, 0,
                                                           rawMsg);

        cmdMsg.debugtype = RadioTypes::idleCommand;
        break;

      case StageWaitForThrow:
        if (stageChange) {
          cout << "Waiting to be thrown\n";
          cout << "Hit red button to stop program & exit.\n";
        }

        {

          //this maneuver should cause us to end upside down
          double cmdThrust(2.0);
          Vec3d cmdAngVel(0, 0, 0);

          unsigned flags = 0;

          flags |= RadioTypes::ReservedFlags::disableOnboardStateSafetyChecks;  //disable the upside-down check
          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, flags,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg);
          cmdMsg.debugvals[0] = float(cmdThrust);
          cmdMsg.debugvals[1] = float(cmdAngVel.x);
          cmdMsg.debugvals[2] = float(cmdAngVel.y);
          cmdMsg.debugvals[3] = float(cmdAngVel.z);
          cmdMsg.debugtype = RadioTypes::externalRatesCmd;
        }

        if (estState.pos.z > THROWN_DETECTION_HEIGHT) {
          printf("throw detected!\n");
          flightStage = StageDisturbanceRecover;
        }

        if (jsButtonStop) {
          flightStage = StageComplete;
        }
        break;

      case StageDisturbanceRecover:
        if (stageChange) {
          cout << "Recovery stage\n";
        }

        if (!safetyNet.GetIsSafe()) {
          flightStage = StageEmergency;
        }

        {

          Vec3d cmdAngVel;
          double cmdThrust;
          Vec3d cmdPos = desiredPosition;
          cmdPos.z = RECOVERY_HEIGHT;
          desiredYawAngle = 0;
          errAtt = Rotationf::Identity();
          ctrl.Run(estState.pos, estState.vel, estState.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle, cmdAngVel,
                   cmdThrust);

          Vec3f desRedAttRotAx = Vec3f(errAtt.Inverse() * Vec3f(0, 0, 1)).Cross(
              Vec3f(0, 0, 1));
          float desRedAttRotAn_cos = Vec3f(errAtt.Inverse() * Vec3f(0, 0, 1))
              .Dot(Vec3f(0, 0, 1));
          float desRedAttRotAn;
          if (desRedAttRotAn_cos >= 1.0f) {
            desRedAttRotAn = 0;
          } else if (desRedAttRotAn_cos <= -1.0f) {
            desRedAttRotAn = float(M_PI);
          } else {
            desRedAttRotAn = acosf(desRedAttRotAn_cos);
          }

          //Tell the estimator:
          est->SetPredictedValues(
              cmdAngVel,
              (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          unsigned flags = 0;
          if (stageTimer.GetSeconds<double>() < 1.0) {
            flags |= RadioTypes::ReservedFlags::disableOnboardStateSafetyChecks;  //disable the upside-down check
          }
          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, flags,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg);
          cmdMsg.debugvals[0] = float(cmdThrust);
          cmdMsg.debugvals[1] = float(cmdAngVel.x);
          cmdMsg.debugvals[2] = float(cmdAngVel.y);
          cmdMsg.debugvals[3] = float(cmdAngVel.z);
          cmdMsg.debugtype = RadioTypes::externalRatesCmd;

          cmdMsg.debugvals[5] = errAtt.ToRotationVector().GetNorm2();
          cmdMsg.debugvals[6] = desRedAttRotAn;
          cmdMsg.debugvals[7] = estState.angVel.GetNorm2();
        }

        if (jsButtonStop) {
          flightStage = StageLanding;
        }

        if (stageTimer.GetSeconds<double>() > RECOVERY_TIME) {
          flightStage = StageDisturbanceReturn;
        }

        break;
      case StageDisturbanceReturn:
        if (stageChange) {
          cout << "Return to hover stage\n";
        }

        if (!safetyNet.GetIsSafe()) {
          flightStage = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          Vec3d cmdPos = desiredPosition;
          cmdPos.z = RECOVERY_HEIGHT;
          cmdPos.z -= RECOVER_DESCENT_SPEED * stageTimer.GetSeconds<double>();  //slowly go down.
          if (cmdPos.z < desiredPosition.z) {
            flightStage = StageLanding;
          }
          desiredYawAngle = 0;
          errAtt = Rotationf::Identity();
          ctrl.Run(estState.pos, estState.vel, estState.att, cmdPos,
                   Vec3d(0, 0, -RECOVER_DESCENT_SPEED), Vec3d(0, 0, 0),
                   desiredYawAngle, cmdAngVel, cmdThrust);

          //Tell the estimator:
          est->SetPredictedValues(
              cmdAngVel,
              (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          unsigned flags = 0;
          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, flags,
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
            flightStage = StageWaitForThrow;
          }

          desiredYawAngle = 0;
          errAtt = Rotationf::Identity();
          ctrl.Run(estState.pos, estState.vel, estState.att, cmdPos,
                   Vec3d(0, 0, -LANDING_SPEED), Vec3d(0, 0, 0), desiredYawAngle, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est->SetPredictedValues(
              cmdAngVel,
              (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          unsigned flags = 0;
          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, flags,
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
          cout << "Done. Motors off.\n";
        }

        {
          est->SetPredictedValues(Vec3d(0, 0, 0), Vec3d(0, 0, 0));

          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId, 0,
                                                             rawMsg);

          cmdMsg.debugtype = RadioTypes::idleCommand;
        }
        if (stageTimer.GetSeconds<double>() > 1.0) {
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

        RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId, 0,
                                                           rawMsg);
        cmdMsg.debugtype = RadioTypes::emergencyKillOne;
        break;

    }

    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg.raw[i] = rawMsg[i];
    }
    cmdMsg.header.stamp = ros::Time::now();
    cmdMsg.vehicleID = vehicleId;
    cmdMsg.debugvals[4] = float(flightStage);  //for debugging

    pubCmd.publish(cmdMsg);

    loop_rate.sleep();
  }

  rosThread.join();
  return 0;
}
