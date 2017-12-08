#include <iostream>
#include <thread>

#include "ros/ros.h"
#include <boost/thread/thread.hpp>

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

shared_ptr<MocapStateEstimator> est1;
shared_ptr<MocapStateEstimator> est2;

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
  if (est1->GetID() == msg.vehicleID) {
    ROS_DEBUG_ONCE("here 1");
    est1->UpdateWithMeasurement(
        Vec3d(msg.posx, msg.posy, msg.posz),
        Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
  } else {
    ROS_DEBUG_ONCE("here 2");
    est2->UpdateWithMeasurement(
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
//  ros::spin();
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ros::waitForShutdown();
}

bool controller(int argc, char **argv){

  if (argc < 3) {
    printf("ERROR: Must specify two vehicle IDs\n");
    return -1;
  }

  for (int i = 2; i < argc; i++) {
    if (!strcmp(argv[i], "--no-js")) {
      printf("Disabling joystick use.\n");
      useJoystick = false;
    }
  }

  ros::init(argc, argv, "quad_mocap_rates_control_multiVehicles");

  ros::NodeHandle n;

  ros::Subscriber subMocap1;
  ros::Subscriber subMocap2;

  ros::Publisher pubEstimate1;
  ros::Publisher pubEstimate2;

  ros::Publisher pubCmd1;
  ros::Publisher pubCmd2;

  ros::Subscriber subJoystick = n.subscribe("joystick_values", 1, callback_joystick);

  thread rosThread(rosThreadFn);

  int vehicleId[2];
  vehicleId[0] = atol(argv[1]);
  vehicleId[1] = atol(argv[2]);

  if (vehicleId[0] <= 0 || vehicleId[0] > 255 || vehicleId[1] <= 0 || vehicleId[1] > 255) {
    printf("ERROR: invalid vehicle ID\n");
    return -1;
  }

  subMocap1 = n.subscribe("mocap_output" + std::string(argv[1]), 1, callback_estimator);
  subMocap2 = n.subscribe("mocap_output" + std::string(argv[2]), 1, callback_estimator);

  pubEstimate1 = n.advertise<muellerlab_rostools::estimator_output>("estimator" + std::string(argv[1]), 1);
  pubEstimate2 = n.advertise<muellerlab_rostools::estimator_output>("estimator" + std::string(argv[2]), 1);

  pubCmd1 = n.advertise<muellerlab_rostools::radio_command>("radio_command" + std::string(argv[1]), 1);
  pubCmd2 = n.advertise<muellerlab_rostools::radio_command>("radio_command" + std::string(argv[2]), 1);

  //Set everything up.
  HardwareTimer timer1;
  HardwareTimer timer2;

  est1.reset(new MocapStateEstimator(&timer1, vehicleId[0], systemLatencyTime));
  est2.reset(new MocapStateEstimator(&timer2, vehicleId[1], systemLatencyTime));

  QuadcopterController ctrl1;
  QuadcopterController ctrl2;

  SafetyNet safetyNet1;
  SafetyNet safetyNet2;

  Vec3d desiredPosition1(0, 1, 2.0);
  Vec3d desiredPosition2(0, -1, 2.0);

  double desiredYawAngle1 = 0 * M_PI / 180.0;
  double desiredYawAngle2 = 0 * M_PI / 180.0;

  cout << "Desired position vehicle " << est1->GetID() << " setpoint = <" << desiredPosition1.x << ","
       << desiredPosition1.y << "," << desiredPosition1.z << ">\n";

  cout << "Desired position vehicle " << est2->GetID() << " setpoint = <" << desiredPosition2.x << ","
       << desiredPosition2.y << "," << desiredPosition2.z << ">\n";

  ros::Rate loop_rate(mainLoopFrequency);

  Timer emergencyTimer1(&timer1);
  Timer emergencyTimer2(&timer2);

  double const EMERGENCY_BUTTON_PERIOD = 0.5;  //if you hold the land button down, it triggers an emergency.

  cout << "Starting main controller.\n";


  bool firstPanic = true;

  FlightStage flightStage1 = StageWaitForEstimatorInit;
  FlightStage flightStage2 = StageWaitForEstimatorInit;

  FlightStage lastFlightStage1 = StageComplete;
  FlightStage lastFlightStage2 = StageComplete;

  Timer stageTimer1(&timer1);  //keep track of time we've been in current stage
  Timer stageTimer2(&timer2);  //keep track of time we've been in current stage

  Vec3d initPosition1;
  Vec3d initPosition2;

  bool shouldQuit = false;

  while (ros::ok() && !shouldQuit) {
    //Publish estimator data:
    muellerlab_rostools::estimator_output estOutMsg1;
    muellerlab_rostools::estimator_output estOutMsg2;

    estOutMsg1.header.stamp = ros::Time::now();
    estOutMsg2.header.stamp = ros::Time::now();

    estOutMsg1.vehicleID = est1->GetID();
    estOutMsg2.vehicleID = est2->GetID();

    MocapStateEstimator::MocapEstimatedState estState1 = est1->GetPrediction(
        systemLatencyTime);
    MocapStateEstimator::MocapEstimatedState estState2 = est2->GetPrediction(
        systemLatencyTime);

    safetyNet1.UpdateWithEstimator(estState1,
                                  est1->GetTimeSinceLastGoodMeasurement());
    safetyNet2.UpdateWithEstimator(estState2,
                                  est2->GetTimeSinceLastGoodMeasurement());

    // vehicle 1
    estOutMsg1.posx = estState1.pos.x;
    estOutMsg1.posy = estState1.pos.y;
    estOutMsg1.posz = estState1.pos.z;

    estOutMsg1.velx = estState1.vel.x;
    estOutMsg1.vely = estState1.vel.y;
    estOutMsg1.velz = estState1.vel.z;

    estOutMsg1.attq0 = estState1.att[0];
    estOutMsg1.attq1 = estState1.att[1];
    estOutMsg1.attq2 = estState1.att[2];
    estOutMsg1.attq3 = estState1.att[3];

    estOutMsg1.attyaw = estState1.att.ToEulerYPR().x;
    estOutMsg1.attpitch = estState1.att.ToEulerYPR().y;
    estOutMsg1.attroll = estState1.att.ToEulerYPR().z;

    estOutMsg1.angvelx = estState1.angVel.x;
    estOutMsg1.angvely = estState1.angVel.y;
    estOutMsg1.angvelz = estState1.angVel.z;

    // vehicle 2
    estOutMsg2.posx = estState2.pos.x;
    estOutMsg2.posy = estState2.pos.y;
    estOutMsg2.posz = estState2.pos.z;

    estOutMsg2.velx = estState2.vel.x;
    estOutMsg2.vely = estState2.vel.y;
    estOutMsg2.velz = estState2.vel.z;

    estOutMsg2.attq0 = estState2.att[0];
    estOutMsg2.attq1 = estState2.att[1];
    estOutMsg2.attq2 = estState2.att[2];
    estOutMsg2.attq3 = estState2.att[3];

    estOutMsg2.attyaw = estState2.att.ToEulerYPR().x;
    estOutMsg2.attpitch = estState2.att.ToEulerYPR().y;
    estOutMsg2.attroll = estState2.att.ToEulerYPR().z;

    estOutMsg2.angvelx = estState2.angVel.x;
    estOutMsg2.angvely = estState2.angVel.y;
    estOutMsg2.angvelz = estState2.angVel.z;

    pubEstimate1.publish(estOutMsg1);
    pubEstimate2.publish(estOutMsg2);

    if (!jsButtonStop) {
      emergencyTimer1.Reset();
      emergencyTimer2.Reset();
    }

    if (emergencyTimer1.GetSeconds<double>() > EMERGENCY_BUTTON_PERIOD || emergencyTimer2.GetSeconds<double>() > EMERGENCY_BUTTON_PERIOD) {
      printf("Panic button!\n");
      safetyNet1.SetUnsafe();
      safetyNet2.SetUnsafe();
    }

    muellerlab_rostools::radio_command cmdMsg1;
    muellerlab_rostools::radio_command cmdMsg2;

    uint8_t rawMsg1[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
    uint8_t rawMsg2[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

    //use this to detect a change in the state machine
    bool stageChange1 = flightStage1 != lastFlightStage1;
    bool stageChange2 = flightStage2 != lastFlightStage2;

    lastFlightStage1 = flightStage1;
    lastFlightStage2 = flightStage2;

    if (stageChange1) {
      stageTimer1.Reset();
    }

    if (stageChange2) {
      stageTimer2.Reset();
    }

    switch (flightStage1) {
      case StageWaitForEstimatorInit:
        if (stageChange1) {
          cout << "Waiting for estimator initialization, id = [" << est1->GetID()
               << "]...\n";
        }

        if (est1->GetIsInitialized()) {
          cout << "Estimator for vehicle id = [" << est1->GetID()
                                                 << "] initialized.\n";
          if (useJoystick) {
            flightStage1 = StageWaitForJoysticStart;
          } else {
            flightStage1 = StageTakeoff;
          }
        }
        //don't send anything in this state.
        break;

      case StageWaitForJoysticStart:
        if (stageChange1) {
          cout
              << "Waiting for Joystick start command. Run with argument `--no-js` to disable. \n";
        }

        if (jsButtonStart) {
          if (!safetyNet1.GetIsSafe()) {
            //Don't take off if unsafe!
            flightStage1 = StageEmergency;
          } else {
            flightStage1 = StageTakeoff;
          }
        }

        RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId[0], 0,
                                                           rawMsg1);

        cmdMsg1.debugtype = RadioTypes::idleCommand;
        break;

      case StageTakeoff:
        if (stageChange1) {
          cout << "Taking off\n";
          initPosition1 = estState1.pos;
        }

        if (!safetyNet1.GetIsSafe()) {
          flightStage1 = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          double const takeOffTime = 2.0;  //[s]
          double frac = stageTimer1.GetSeconds<double>() / takeOffTime;
          if (frac >= 1.0) {
            flightStage1 = StageFlight;
            frac = 1.0;
          }
          Vec3d cmdPos = (1 - frac) * initPosition1 + frac * desiredPosition1;
          ctrl1.Run(estState1.pos, estState1.vel, estState1.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle1, cmdAngVel,
                   cmdThrust);

          ctrl2.Run(estState2.pos, estState2.vel, estState2.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle1, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est1->SetPredictedValues(
              cmdAngVel,
              (estState1.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId[0], 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg1);
          cmdMsg1.debugvals[0] = float(cmdThrust);
          cmdMsg1.debugvals[1] = float(cmdAngVel.x);
          cmdMsg1.debugvals[2] = float(cmdAngVel.y);
          cmdMsg1.debugvals[3] = float(cmdAngVel.z);
          cmdMsg1.debugtype = RadioTypes::externalRatesCmd;

        }
        break;

      case StageFlight:
        if (stageChange1) {
          cout << "Entering flight stage\n";
        }

        if (!safetyNet1.GetIsSafe()) {
          flightStage1 = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          ctrl1.Run(estState1.pos, estState1.vel, estState1.att, desiredPosition1,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle1, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est1->SetPredictedValues(
              cmdAngVel,
              (estState1.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          uint8_t rawMsg1[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId[0], 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg1);
          cmdMsg1.debugvals[0] = float(cmdThrust);
          cmdMsg1.debugvals[1] = float(cmdAngVel.x);
          cmdMsg1.debugvals[2] = float(cmdAngVel.y);
          cmdMsg1.debugvals[3] = float(cmdAngVel.z);
          cmdMsg1.debugtype = RadioTypes::externalRatesCmd;
        }

        if (jsButtonStop) {
          flightStage1 = StageLanding;
        }
        break;

      case StageLanding:
        if (stageChange1) {
          cout << "Starting landing.\n";
        }

        if (!safetyNet1.GetIsSafe()) {
          flightStage1 = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          double const LANDING_SPEED = 0.5;  //m/s
          Vec3d cmdPos = desiredPosition1
              + stageTimer1.GetSeconds<double>() * Vec3d(0, 0, -LANDING_SPEED);
          if (cmdPos.z < 0) {
            flightStage1 = StageComplete;
          }

          ctrl1.Run(estState1.pos, estState1.vel, estState1.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle1, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est1->SetPredictedValues(
              cmdAngVel,
              (estState1.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          uint8_t rawMsg1[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId[0], 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg1);
          cmdMsg1.debugvals[0] = float(cmdThrust);
          cmdMsg1.debugvals[1] = float(cmdAngVel.x);
          cmdMsg1.debugvals[2] = float(cmdAngVel.y);
          cmdMsg1.debugvals[3] = float(cmdAngVel.z);
          cmdMsg1.debugtype = RadioTypes::externalRatesCmd;
        }
        break;

      case StageComplete:
        if (stageChange1) {
          cout << "Landing complete. Idling.\n";
        }

        {
          est1->SetPredictedValues(Vec3d(0, 0, 0), Vec3d(0, 0, 0));

          //Publish the commands:
          uint8_t rawMsg1[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId[0], 0,
                                                             rawMsg1);

          cmdMsg1.debugtype = RadioTypes::idleCommand;
        }
        if (stageTimer1.GetSeconds<double>() > 1.0) {
          cout << "Exiting.";
          shouldQuit = true;
        }
        break;

      default:
      case StageEmergency:
        if (stageChange1) {
          cout << "Emergency stage! Safety net = <"
               << safetyNet1.GetStatusString() << ">.\n";
        }

        RadioTypes::RadioMessageDecoded::CreateKillOneCommand(vehicleId[0], 0,
                                                              rawMsg1);
        cmdMsg1.debugtype = RadioTypes::emergencyKillOne;
        break;

    }

    switch (flightStage2) {
      case StageWaitForEstimatorInit:
        if (stageChange2) {
          cout << "Waiting for estimator initialization, id = [" << est2->GetID()
               << "]...\n";
        }

        if (est2->GetIsInitialized()) {
          cout << "Estimator for vehicle id = [" << est2->GetID()
                                                 << "] initialized.\n";
          if (useJoystick) {
            flightStage2 = StageWaitForJoysticStart;
          } else {
            flightStage2 = StageTakeoff;
          }
        }
        //don't send anything in this state.
        break;

      case StageWaitForJoysticStart:
//        if (stageChange2) {
//          cout
//              << "Waiting for Joystick start command. Run with argument `--no-js` to disable. \n";
//        }

        if (jsButtonStart) {
          if (!safetyNet2.GetIsSafe()) {
            //Don't take off if unsafe!
            flightStage2 = StageEmergency;
          } else {
            flightStage2 = StageTakeoff;
          }
        }

        RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId[1], 0,
                                                           rawMsg2);

        cmdMsg2.debugtype = RadioTypes::idleCommand;
        break;

      case StageTakeoff:
        if (stageChange2) {
          cout << "Taking off\n";
          initPosition2 = estState2.pos;
        }

        if (!safetyNet2.GetIsSafe()) {
          flightStage2 = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          double const takeOffTime = 2.0;  //[s]
          double frac = stageTimer2.GetSeconds<double>() / takeOffTime;
          if (frac >= 1.0) {
            flightStage2 = StageFlight;
            frac = 1.0;
          }
          Vec3d cmdPos = (1 - frac) * initPosition2 + frac * desiredPosition2;

          ctrl2.Run(estState2.pos, estState2.vel, estState2.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle2, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est2->SetPredictedValues(
              cmdAngVel,
              (estState2.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId[1], 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg2);
          cmdMsg2.debugvals[0] = float(cmdThrust);
          cmdMsg2.debugvals[1] = float(cmdAngVel.x);
          cmdMsg2.debugvals[2] = float(cmdAngVel.y);
          cmdMsg2.debugvals[3] = float(cmdAngVel.z);
          cmdMsg2.debugtype = RadioTypes::externalRatesCmd;

        }
        break;

      case StageFlight:
        if (stageChange2) {
          cout << "Entering flight stage\n";
        }

        if (!safetyNet2.GetIsSafe()) {
          flightStage2 = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          ctrl2.Run(estState2.pos, estState2.vel, estState2.att, desiredPosition2,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle2, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est2->SetPredictedValues(
              cmdAngVel,
              (estState2.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          uint8_t rawMsg2[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId[1], 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg2);
          cmdMsg2.debugvals[0] = float(cmdThrust);
          cmdMsg2.debugvals[1] = float(cmdAngVel.x);
          cmdMsg2.debugvals[2] = float(cmdAngVel.y);
          cmdMsg2.debugvals[3] = float(cmdAngVel.z);
          cmdMsg2.debugtype = RadioTypes::externalRatesCmd;
        }

        if (jsButtonStop) {
          flightStage2 = StageLanding;
        }
        break;

      case StageLanding:
        if (stageChange2) {
          cout << "Starting landing.\n";
        }

        if (!safetyNet2.GetIsSafe()) {
          flightStage2 = StageEmergency;
        }

        {
          Vec3d cmdAngVel;
          double cmdThrust;
          double const LANDING_SPEED = 0.5;  //m/s
          Vec3d cmdPos = desiredPosition2
              + stageTimer2.GetSeconds<double>() * Vec3d(0, 0, -LANDING_SPEED);
          if (cmdPos.z < 0) {
            flightStage2 = StageComplete;
          }

          ctrl2.Run(estState2.pos, estState2.vel, estState2.att, cmdPos,
                   Vec3d(0, 0, 0), Vec3d(0, 0, 0), desiredYawAngle2, cmdAngVel,
                   cmdThrust);

          //Tell the estimator:
          est2->SetPredictedValues(
              cmdAngVel,
              (estState2.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

          //Publish the commands:
          uint8_t rawMsg2[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId[1], 0,
                                                              float(cmdThrust),
                                                              Vec3f(cmdAngVel),
                                                              rawMsg2);
          cmdMsg2.debugvals[0] = float(cmdThrust);
          cmdMsg2.debugvals[1] = float(cmdAngVel.x);
          cmdMsg2.debugvals[2] = float(cmdAngVel.y);
          cmdMsg2.debugvals[3] = float(cmdAngVel.z);
          cmdMsg2.debugtype = RadioTypes::externalRatesCmd;

        }
        break;

      case StageComplete:
        if (stageChange2) {
          cout << "Landing complete. Idling.\n";
        }

        {
          est2->SetPredictedValues(Vec3d(0, 0, 0), Vec3d(0, 0, 0));

          //Publish the commands:
          uint8_t rawMsg2[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];

          RadioTypes::RadioMessageDecoded::CreateIdleCommand(vehicleId[1], 0,
                                                             rawMsg2);

          cmdMsg2.debugtype = RadioTypes::idleCommand;
        }
        if (stageTimer2.GetSeconds<double>() > 1.0) {
          cout << "Exiting.";
          shouldQuit = true;
        }
        break;

      default:
      case StageEmergency:
        if (stageChange2) {
          cout << "Emergency stage! Safety net = <"
               << safetyNet2.GetStatusString() << ">.\n";
        }

        RadioTypes::RadioMessageDecoded::CreateKillOneCommand(vehicleId[1], 0,
                                                              rawMsg2);

        cmdMsg2.debugtype = RadioTypes::emergencyKillOne;
        break;

    }

    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg1.raw[i] = rawMsg1[i];
    }

    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg2.raw[i] = rawMsg2[i];
    }

    cmdMsg1.header.stamp = ros::Time::now();
    cmdMsg2.header.stamp = ros::Time::now();

    cmdMsg1.vehicleID = vehicleId[0];
    cmdMsg2.vehicleID = vehicleId[1];

    pubCmd1.publish(cmdMsg1);
    pubCmd2.publish(cmdMsg2);

    loop_rate.sleep();
  }

  rosThread.join();

  return 1;
}

int main(int argc, char **argv) {

  controller(argc, argv);
  return 0;

}
