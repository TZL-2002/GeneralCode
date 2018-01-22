#include <iostream>
#include <thread>
#include <stdint.h>

#include "ros/ros.h"
#include "std_msgs/String.h"

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/estimator_output.h"
#include "muellerlab_rostools/radio_command.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"

using namespace std;

double const CMD_THRUST_VAL = 9.81;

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

  ros::init(argc, argv, "test_motors" + std::to_string(vehicleId));

  ros::NodeHandle n;
  ros::Publisher pubCmd = n.advertise<muellerlab_rostools::radio_command>(
      "radio_command" + std::to_string(vehicleId), 1);

//Set everything up.
  HardwareTimer timer;

  double const mainLoopFrequency = 50;  //Hz

  ros::Rate loop_rate(mainLoopFrequency);
  while (ros::ok()) {
    ros::spinOnce();

    Vec3d cmdAngVel(0, 0, 0);
    double cmdThrust(CMD_THRUST_VAL);
    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
    RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, 0,
                                                        float(cmdThrust),
                                                        Vec3f(cmdAngVel),
                                                        rawMsg);

    muellerlab_rostools::radio_command cmdMsg;
    cmdMsg.header.stamp = ros::Time::now();
    cmdMsg.vehicleID = vehicleId;
    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg.raw[i] = rawMsg[i];
    }
    cmdMsg.debugvals[0] = float(cmdThrust);
    cmdMsg.debugvals[1] = float(cmdAngVel.x);
    cmdMsg.debugvals[2] = float(cmdAngVel.y);
    cmdMsg.debugvals[3] = float(cmdAngVel.z);
    pubCmd.publish(cmdMsg);

    RadioTypes::RadioMessageDecoded sent(rawMsg);

    loop_rate.sleep();
  }

  return 0;
}
