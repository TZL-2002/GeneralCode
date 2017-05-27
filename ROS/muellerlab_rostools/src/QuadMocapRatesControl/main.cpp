#include <iostream>
#include <thread>

#include "ros/ros.h"

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/estimator_output.h"
#include "muellerlab_rostools/radio_command.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/QuadcopterController.hpp"

using namespace Offboard;
using namespace std;

shared_ptr<MocapStateEstimator> est;

double volatile lastMeasPosz = 0;

void callback_estimator(const muellerlab_rostools::mocap_output& msg) {
  //TODO FIXME: For now, we always assume the mocap is us. Mocap doesn't know about IDs yet.
//  if (est->GetID() == msg.vehicleID) {
  est->UpdateWithMeasurement(
      Vec3d(msg.posx, msg.posy, msg.posz),
      Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
  lastMeasPosz = msg.posz;
//  }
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

  ros::NodeHandle n;
  ros::Subscriber subMocap = n.subscribe("mocap_output", 1000,
                                         callback_estimator);
  ros::Publisher pubEstimate = n
      .advertise<muellerlab_rostools::estimator_output>("estimator", 1000);
  ros::Publisher pubCmd = n.advertise<muellerlab_rostools::radio_command>(
      "radio_command", 1000);

  bool const useRatesCommands = true;

  //Set everything up.
  HardwareTimer timer;

  est.reset(new MocapStateEstimator(&timer, vehicleId));
  QuadcopterController ctrl;

  double const mainLoopFrequency = 50;  //Hz

  double const systemLatencyTime = 30e-3;  // latency in measurements & commands[s]

  Vec3d desiredPosition(1, 0, 2.0);

  cout << "Desired position setpoint = <" << desiredPosition.x << ","
       << desiredPosition.y << "," << desiredPosition.z << ">\n";

  cout << "Waiting for estimator initialization, id = [" << est->GetID()
       << "]...\n";
  while (ros::ok()) {
    if (est->GetIsInitialized()) {
      break;
    } else {
      //don't try to run a controller without a proper estimate!
      ros::spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

  int const STARTUP_TIME = 1;
  cout << "Estimator initialized, continuing. Now sending " << STARTUP_TIME
       << "s worth of `idle` commands.\n";

  Timer t2(&timer);
  ros::Rate loop_rate(mainLoopFrequency);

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

  while (ros::ok()) {
    ros::spinOnce();

    //Publish estimator data:
    muellerlab_rostools::estimator_output estOutMsg;
    estOutMsg.header.stamp = ros::Time::now();
    estOutMsg.vehicleID = est->GetID();

    MocapStateEstimator::MocapEstimatedState estState = est->GetPrediction(
        systemLatencyTime);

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

    Vec3d cmdAngVel;
    double cmdThrust;
    ctrl.Run(estState.pos, estState.vel, estState.att, desiredPosition,
             Vec3d(0, 0, 0), Vec3d(0, 0, 0), cmdAngVel, cmdThrust);

    //todo, fixme: hack-ish thrust limits.
    if (cmdThrust < 0) {
      cmdThrust = 0;
    } else if (cmdThrust > 20) {
      cmdThrust = 20;
    }

    //Tell the estimator:
    est->SetPredictedValues(
        cmdAngVel,
        (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));

    //Publish the commands:
    muellerlab_rostools::radio_command cmdMsg;
    cmdMsg.header.stamp = ros::Time::now();
    cmdMsg.vehicleID = vehicleId;
    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
    if (useRatesCommands) {
      RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, 0,
                                                          float(cmdThrust),
                                                          Vec3f(cmdAngVel),
                                                          rawMsg);
      for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE;
          i++) {
        cmdMsg.raw[i] = rawMsg[i];
      }
      cmdMsg.debugvals[0] = float(cmdThrust);
      cmdMsg.debugvals[1] = float(cmdAngVel.x);
      cmdMsg.debugvals[2] = float(cmdAngVel.y);
      cmdMsg.debugvals[3] = float(cmdAngVel.z);
      pubCmd.publish(cmdMsg);
    } else {
      RadioTypes::RadioMessageDecoded::CreatePositionCommand(vehicleId, 0,
                                                             desiredPosition,
                                                             rawMsg);
      for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE;
          i++) {
        cmdMsg.raw[i] = rawMsg[i];
      }
      cmdMsg.debugvals[0] = float(desiredPosition.x);
      cmdMsg.debugvals[1] = float(desiredPosition.y);
      cmdMsg.debugvals[2] = float(desiredPosition.z);
      cmdMsg.debugvals[3] = float(0);
      pubCmd.publish(cmdMsg);
    }

    loop_rate.sleep();
  }

  return 0;
}
