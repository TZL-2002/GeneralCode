#include <iostream>
#include <thread>

#include "ros/ros.h"
#include "std_msgs/String.h"

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/estimator_output.h"

#include "Common/Time/HardwareTimer.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/QuadcopterController.hpp"

using namespace Offboard;
using namespace std;

shared_ptr<MocapStateEstimator> est;

void callback_estimator(const muellerlab_rostools::mocap_output& msg) {
  if (!est){
    return;
  }

  est->UpdateWithMeasurement(Vec3d(msg.posx, msg.posy, msg.posz), Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "estimator_test");

  ros::NodeHandle n;
  ros::Subscriber subMocap = n.subscribe("mocap_output", 1000,
                                         callback_estimator);
  ros::Publisher pubEstimate = n
      .advertise<muellerlab_rostools::estimator_output>("estimator", 1000);

  //Set everything up.
  HardwareTimer timer;

  est.reset(new MocapStateEstimator(&timer));
  QuadcopterController ctrl;

  double const mainLoopFrequency = 50;  //Hz

  Vec3d desiredPosition(0, 0, 2.0);

  cout << "Waiting for estimator initialization...\n";
  while (ros::ok()) {
    if (est->GetIsInitialized()) {
      break;
    } else {
      //don't try to run a controller without a proper estimate!
      ros::spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  cout << "Estimator initialized, continuing.\n";

  ros::Rate loop_rate(mainLoopFrequency);
  while (ros::ok()) {
    ros::spinOnce();
    Vec3d const predAcc(0, 0, 0);
    Vec3d const predAngVel(0, 0, 0);
    est->Predict(predAcc, predAngVel);

    Vec3d cmdAngVel;
    double cmdThrust;
    ctrl.Run(est->GetPosition(), est->GetVelocity(), est->GetAttitude(),
             desiredPosition, Vec3d(0, 0, 0), Vec3d(0, 0, 0), cmdAngVel,
             cmdThrust);

    //Publish estimator data:
    muellerlab_rostools::estimator_output estOutMsg;
    estOutMsg.header.stamp = ros::Time::now();

    estOutMsg.posx = est->GetPosition().x;
    estOutMsg.posy = est->GetPosition().y;
    estOutMsg.posz = est->GetPosition().z;

    estOutMsg.velx = est->GetVelocity().x;
    estOutMsg.vely = est->GetVelocity().y;
    estOutMsg.velz = est->GetVelocity().z;

    estOutMsg.attq0 = est->GetAttitude()[0];
    estOutMsg.attq1 = est->GetAttitude()[1];
    estOutMsg.attq2 = est->GetAttitude()[2];
    estOutMsg.attq3 = est->GetAttitude()[3];

    estOutMsg.attyaw = est->GetAttitude().ToEulerYPR().x;
    estOutMsg.attpitch = est->GetAttitude().ToEulerYPR().y;
    estOutMsg.attroll = est->GetAttitude().ToEulerYPR().z;

    estOutMsg.angvelx = est->GetAngularVelocity().x;
    estOutMsg.angvely = est->GetAngularVelocity().y;
    estOutMsg.angvelz = est->GetAngularVelocity().z;

    pubEstimate.publish(estOutMsg);
    //todo: transmit the commanded thrust, angular velocity
    loop_rate.sleep();
  }

  return 0;
}
