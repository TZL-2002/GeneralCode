#include <iostream>
#include <thread>

#include "ros/ros.h"

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/estimator_output.h"
#include "muellerlab_rostools/radio_command.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Logic/QuadcopterPositionController.hpp"
#include "Components/Offboard/SafetyNet.hpp"

using namespace Offboard;
using namespace std;

shared_ptr<MocapStateEstimator> est;

void callback_estimator(const muellerlab_rostools::mocap_output& msg) {
  if (est->GetID() == msg.vehicleID) {
    est->UpdateWithMeasurement(
        Vec3d(msg.posx, msg.posy, msg.posz),
        Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
  }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "quad_mocap_acceleration_control");

  if (argc < 2) {
    printf("ERROR: Must specify the vehicle ID\n");
    return -1;
  }

  int vehicleId = atol(argv[1]);
  if (vehicleId <= 0 || vehicleId > 255) {
    printf("ERROR: invalid vehicle ID\n");
    return -1;
  }

  std::string vehicle_namespace = "vehicle";
  vehicle_namespace.append(argv[1]);

  ros::NodeHandle n;
  ros::Subscriber subMocap = n.subscribe("mocap_output", 1,
                                         callback_estimator);
  ros::Publisher pubEstimate = n.advertise
      < muellerlab_rostools::estimator_output > (vehicle_namespace + "/estimator", 1);
  ros::Publisher pubCmd = n.advertise < muellerlab_rostools::radio_command
      > (vehicle_namespace + "/radio_command", 1);

  double const systemLatencyTime = 30e-3;  // latency in measurements & commands[s]

  //Set everything up.
  HardwareTimer timer;

  est.reset(new MocapStateEstimator(&timer, vehicleId, systemLatencyTime));
  Onboard::QuadcopterPositionController ctrlPos;
  SafetyNet safetyNet;

  const float timeConstYaw = 1.0f;
  const float posControl_natFreq = 1.0f;
  const float posControl_damping = 0.7f;
  ctrlPos.SetParameters(posControl_natFreq, posControl_damping);

  double const mainLoopFrequency = 50;  //Hz

  Vec3d desiredPosition(0.0, 0.0, 1.0);
  double desYawAngleDeg = 0;  //[deg]

  cout << "Desired position setpoint = <" << desiredPosition.x << ","
       << desiredPosition.y << "," << desiredPosition.z << ">\n";
  cout << "Desired yaw angle = " << desYawAngleDeg << "deg\n";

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

    //desired acceleration, in world-fixed frame.
    Vec3f const cmdAcc = ctrlPos.GetDesAcceleration(Vec3f(estState.pos),
                                                    Vec3f(estState.vel),
                                                    Vec3f(desiredPosition),
                                                    Vec3f(0, 0, 0),
                                                    Vec3f(0, 0, 0));

    //ugly, lazy hack -- there will be a nicer, geometric trick to do this too, no euler angles
    double yaw = estState.att.ToEulerYPR()[0];
    Rotationf yawCorrection = Rotationd::FromEulerYPR(float(yaw), 0, 0);
    Vec3f cmdAccYawed = yawCorrection.Inverse() * cmdAcc;

    double yawError = desYawAngleDeg * M_PI / 180 - yaw;
    if (yawError > M_PI) {
      yawError -= 2 * M_PI;
    } else if (yawError < -M_PI) {
      yawError += 2 * M_PI;
    }

    float const desYawRate = yawError / timeConstYaw;

    //Tell the estimator:
    est->SetPredictedValues(Vec3d(0, 0, double(desYawRate)), cmdAcc);

    //Publish the commands:
    muellerlab_rostools::radio_command cmdMsg;
    cmdMsg.header.stamp = ros::Time::now();
    cmdMsg.vehicleID = vehicleId;
    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
    RadioTypes::RadioMessageDecoded::CreateAccelerationCommand(vehicleId, 0,
                                                               cmdAccYawed,
                                                               desYawRate,
                                                               rawMsg);
    cmdMsg.debugvals[0] = float(cmdAccYawed.x);
    cmdMsg.debugvals[1] = float(cmdAccYawed.y);
    cmdMsg.debugvals[2] = float(cmdAccYawed.z);
    cmdMsg.debugvals[3] = float(desYawRate);
    cmdMsg.debugtype = RadioTypes::externalAccelerationCmd;

    if (!safetyNet.GetIsSafe()) {
      printf("Unsafe conditions! Net state = <%s>\n",
             safetyNet.GetStatusString().c_str());
      RadioTypes::RadioMessageDecoded::CreateKillOneCommand(vehicleId, 0,
                                                            rawMsg);
      cmdMsg.debugtype = RadioTypes::emergencyKillOne;
    }
    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg.raw[i] = rawMsg[i];
    }
    pubCmd.publish(cmdMsg);

    loop_rate.sleep();
  }

  return 0;
}
