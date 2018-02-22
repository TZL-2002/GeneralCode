/* A simple simulator for a single quadcopter.
 *
 */

#include <memory>
#include <mutex>
#include <Eigen/Dense>

#include <ros/ros.h>

#include "Common/Time/ManualTimer.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Components/Simulation/Quadcopter.hpp"
#include "Components/Simulation/UWBNetwork.hpp"
#include "Components/Simulation/CommunicationsDelay.hpp"

#include <fstream>

#include "muellerlab_rostools/mocap_output.h"
#include "muellerlab_rostools/simulator_truth.h"
#include "muellerlab_rostools/radio_command.h"
#include "muellerlab_rostools/telemetry.h"

using namespace std;

struct {
  mutex msgMutex;  //protect against concurrency problems
  shared_ptr<
      Simulation::CommunicationsDelay<
          RadioTypes::RadioMessageDecoded::RawMessage> > queue;
} cmdRadioChannel;

void callbackRadioCmd(const muellerlab_rostools::radio_command& msg) {
  std::lock_guard<std::mutex> guard(cmdRadioChannel.msgMutex);

  //todo: should be a nicer way to do this, using e.g. memcpy...
  RadioTypes::RadioMessageDecoded::RawMessage rawMsg;
  for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
    rawMsg.raw[i] = msg.raw[i];
  }
  cmdRadioChannel.queue->AddMessage(rawMsg);
}

template<typename Real>
string toCSV(const Vec3<Real> v) {
  stringstream ss;
  ss << v.x << "," << v.y << "," << v.z << ",";
  return ss.str();
}

int main(int argc, char **argv) {
  ////////////////////////////////////////////////////////////////
  //ROS setup
  ////////////////////////////////////////////////////////////////

  if (argc < 2) {
    printf("ERROR: Must specify the vehicle ID\n");
    return -1;
  }

  int const vehicleId = atol(argv[1]);
  if (vehicleId <= 0 || vehicleId > 255) {
    printf("ERROR: invalid vehicle ID\n");
    return -1;
  }

  ros::init(argc, argv, "simulator");

  ros::NodeHandle n;
  ros::Subscriber subRadioCmd = n.subscribe("radio_command" + std::to_string(vehicleId), 1,
                                            callbackRadioCmd);
                                            
  ros::Publisher pubSimTruth = n.advertise
      < muellerlab_rostools::simulator_truth > ("simulator_truth" + std::to_string(vehicleId), 1);
  ros::Publisher pubMoCap = n.advertise < muellerlab_rostools::mocap_output
      > ("mocap_output" + std::to_string(vehicleId), 1);
  ros::Publisher pubTelemetry = n.advertise < muellerlab_rostools::telemetry
      > ("telemetry" + std::to_string(vehicleId), 1);

  ////////////////////////////////////////////////////////////////
  //Simulator setup
  ////////////////////////////////////////////////////////////////
  //Basic timing:
  const double frequencySimulation = 500.0;  //run the simulation at this rate
  const double frequencyMocapOutput = 200;  //[s] Ideally, 1/mocapOuptputFreq is a constant multiple of 1/frequencySimulation.
  const double frequencyTelemetry = 100;  //[s] Ideally, 1/mocapOuptputFreq is a constant multiple of 1/frequencySimulation.

  const double endTime = 10.0f;  //[s]
  HardwareTimer simTimer;

  //Create the quadcopter:
  Onboard::QuadcopterConstants::QuadcopterType quadcopterType =
      Onboard::QuadcopterConstants::QC_TYPE_CF_STANDARD;

  Onboard::QuadcopterConstants vehConsts(quadcopterType);
  //Create the quadcopter:
  double const mass = vehConsts.mass;  //[kg]
  double const inertia_xx = vehConsts.inertia_xx;  //[kg.m**2]
  double const inertia_yy = inertia_xx;  //[kg.m**2]
  double const inertia_zz = vehConsts.inertia_zz;  //[kg.m**2]
  double armLength = vehConsts.armLength;  //[m]
  double propThrustFromSpeedSqr = vehConsts.propellerThrustFromSpeedSqr;  //[N/(rad/s)**2]
  double propTorqueFromSpeedSqr = vehConsts.propellerTorqueFromThrust
      * vehConsts.propellerThrustFromSpeedSqr;

  double motorTimeConst = 0.004;  //totally made up. [s]
  double motorInertia = 0;  //Motor & Propeller. Set to zero for now. [kg.m**2]
  double motorMinSpeed = 0;  //[rad/s]
  double motorMaxSpeed = 2700;  //[rad/s]

  Vec3d centreOfMassError = Vec3d(0, 0, 0);

  //noise in the UWB system:
  double uwbNoiseStdDev = 50e-3;  //[m]
  double uwbOutlierProb = 0.01;
  double uwbOutlierStdDev = 10;  //[m]

  Eigen::Matrix<double, 3, 3> inertiaMatrix;
  inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;

  //drag coefficients
  Vec3d linDragCoeffB = Vec3d(vehConsts.linDragCoeffBx,
                              vehConsts.linDragCoeffBy,
                              vehConsts.linDragCoeffBz);

  shared_ptr<Simulation::Quadcopter<Onboard::QuadcopterLogic>> quad;
  quad.reset(
      new Simulation::Quadcopter<Onboard::QuadcopterLogic>(
                                 &simTimer, mass, inertiaMatrix, armLength,
                                 centreOfMassError, motorMinSpeed,
                                 motorMaxSpeed, propThrustFromSpeedSqr,
                                 propTorqueFromSpeedSqr, motorTimeConst,
                                 motorInertia, linDragCoeffB, vehicleId, quadcopterType,
                                 1.0 / frequencySimulation));

  //The communication transport delay:
  double const timeDelayOffboardControlLoop = 20e-3;  //[s] TODO: we should measure this!

  //create an initial error:
  Vec3d const initErrPos = Vec3d(0, 0, 0);
  Rotationd const initErrAtt = Rotationd::FromEulerYPR(0 * M_PI / 180.0,
                                                       0 * M_PI / 180.0, 0);
  quad->SetPosition(initErrPos);
  quad->SetAttitude(initErrAtt);

  cmdRadioChannel.queue.reset(
      new Simulation::CommunicationsDelay<
          RadioTypes::RadioMessageDecoded::RawMessage>(
          &simTimer, timeDelayOffboardControlLoop));

  //Create other UWB objects:
  double const uwbNetworkRangingPeriod = 1.0 / 100;  //[s], runs at approx. 100Hz.

  //Create some static UWB radios (Ids = 2,3,4)
  vector<shared_ptr<Simulation::UWBRadio> > staticRadios;

  shared_ptr<Simulation::UWBRadio> r2, r3, r4;
  r2.reset(new Simulation::UWBRadio(&simTimer, 2));
  r2->SetPosition(Vec3d(10, 0, 0));
  r3.reset(new Simulation::UWBRadio(&simTimer, 3));
  r3->SetPosition(Vec3d(0, 10, 0));
  r4.reset(new Simulation::UWBRadio(&simTimer, 4));
  r4->SetPosition(Vec3d(0, 0, 10));

  //add all radios to the network
  shared_ptr<Simulation::UWBNetwork> uwbNetwork;
  uwbNetwork.reset(
      new Simulation::UWBNetwork(&simTimer, uwbNetworkRangingPeriod));
  uwbNetwork->SetNoiseProperties(uwbNoiseStdDev, uwbOutlierProb,
                                 uwbOutlierStdDev);
  uwbNetwork->AddRadio(r2);
  uwbNetwork->AddRadio(r3);
  uwbNetwork->AddRadio(r4);
  uwbNetwork->AddRadio(quad->GetRadio());

  //Tell the quadcopter's firmware about the radios:
  quad->AddUWBRadioTarget(r2->GetId(), r2->GetPosition());
  quad->AddUWBRadioTarget(r3->GetId(), r3->GetPosition());
  quad->AddUWBRadioTarget(r4->GetId(), r4->GetPosition());

  //where we want the quadcopter to fly to:
  Vec3d desPos(0, 0, 1.5);
  double posAmpl = 1.0;  //[m]
  double posFreq = 0.0;  //[rad/s]

  printf("Starting simulation\n");
  Timer t(&simTimer);
  double timePrintNextInfo = 0;

  double timePublishNextMocap = 0;
  double timePublishNextTelemetry = 0;

  ros::Rate loop_rate(frequencySimulation);

  Timer cmdRadioTimer(&simTimer);
  while (ros::ok()) {
    ros::spinOnce();
    //want to fly a sinusoid:
    desPos.x = posAmpl * sin(posFreq * t.GetSeconds<double>());
    quad->Run();
    uwbNetwork->Run();

    if (t.GetSeconds<double>() > timePrintNextInfo) {
      timePrintNextInfo += 1;
      cout << "Current sim time = " << int(t.GetSeconds<double>() + 0.5)
           << "s; pos = <" << toCSV(quad->GetPosition()) << ">\n";
    }

    {
      //see if there are any new radio messages. We put this in {braces} for the scoped mutex trick
      std::lock_guard<std::mutex> guard(cmdRadioChannel.msgMutex);

      if (cmdRadioChannel.queue->HaveNewMessage()) {
        quad->SetCommandRadioMsg(cmdRadioChannel.queue->GetMessage());
      }
    }

    if (t.GetSeconds<double>() > timePublishNextMocap) {
      timePublishNextMocap += 1 / frequencyMocapOutput;

      muellerlab_rostools::mocap_output mocapOutMsg;
      mocapOutMsg.header.stamp = ros::Time::now();

      mocapOutMsg.vehicleID = vehicleId;

      //TODO: noise!
      Vec3d measPos = quad->GetPosition();
      Rotationd measAtt = quad->GetAttitude();

      mocapOutMsg.posx = measPos.x;
      mocapOutMsg.posy = measPos.y;
      mocapOutMsg.posz = measPos.z;

      mocapOutMsg.attq0 = measAtt[0];
      mocapOutMsg.attq1 = measAtt[1];
      mocapOutMsg.attq2 = measAtt[2];
      mocapOutMsg.attq3 = measAtt[3];

      measAtt.ToEulerYPR(mocapOutMsg.attyaw, mocapOutMsg.attpitch,
                         mocapOutMsg.attroll);

      pubMoCap.publish(mocapOutMsg);

      //Publish also the simulation truth:
      muellerlab_rostools::simulator_truth simTruthMsg;
      simTruthMsg.header.stamp = ros::Time::now();
      simTruthMsg.posx = quad->GetPosition().x;
      simTruthMsg.posy = quad->GetPosition().y;
      simTruthMsg.posz = quad->GetPosition().z;

      simTruthMsg.velx = quad->GetVelocity().x;
      simTruthMsg.vely = quad->GetVelocity().y;
      simTruthMsg.velz = quad->GetVelocity().z;

      simTruthMsg.attq0 = quad->GetAttitude()[0];
      simTruthMsg.attq1 = quad->GetAttitude()[1];
      simTruthMsg.attq2 = quad->GetAttitude()[2];
      simTruthMsg.attq3 = quad->GetAttitude()[3];
      quad->GetAttitude().ToEulerYPR(simTruthMsg.attyaw, simTruthMsg.attpitch,
                                     simTruthMsg.attroll);

      simTruthMsg.angvelx = quad->GetAngularVelocity().x;
      simTruthMsg.angvely = quad->GetAngularVelocity().y;
      simTruthMsg.angvelz = quad->GetAngularVelocity().z;

      pubSimTruth.publish(simTruthMsg);
    }

    if (t.GetSeconds<double>() > timePublishNextTelemetry) {
      //Telemetry message
      timePublishNextTelemetry += 1 / frequencyTelemetry;

      muellerlab_rostools::telemetry telMsgOut;
      //Fill out the telemetry package
      TelemetryPacket::data_packet_t dataPacketRaw1, dataPacketRaw2;
      quad->GetTelemetryDataPackets(dataPacketRaw1, dataPacketRaw2);

      TelemetryPacket::TelemetryPacket dataPacket1, dataPacket2;
      TelemetryPacket::DecodeTelemetryPacket(dataPacketRaw1, dataPacket1);
      TelemetryPacket::DecodeTelemetryPacket(dataPacketRaw2, dataPacket2);

      telMsgOut.packetNumber = dataPacket1.packetNumber;
      for (int i = 0; i < 3; i++) {
        telMsgOut.accelerometer[i] = dataPacket1.accel[i];
        telMsgOut.rateGyro[i] = dataPacket1.gyro[i];
        telMsgOut.position[i] = dataPacket1.position[i];
      }

      for (int i = 0; i < 4; i++) {
        telMsgOut.motorForces[i] = dataPacket1.motorForces[i];
      }
      telMsgOut.batteryVoltage = dataPacket1.battVoltage;

      for (int i = 0; i < TelemetryPacket::TelemetryPacket::NUM_DEBUG_FLOATS;
          i++) {
        telMsgOut.debugVals[i] = dataPacket2.debugVals[i];
      }

      Vec3f attYPR = Rotationf::FromVectorPartOfQuaternion(
          Vec3f(dataPacket2.attitude[0], dataPacket2.attitude[1],
                dataPacket2.attitude[2])).ToEulerYPR();
      for (int i = 0; i < 3; i++) {
        telMsgOut.velocity[i] = dataPacket2.velocity[i];
        telMsgOut.attitude[i] = dataPacket2.attitude[i];
        telMsgOut.attitudeYPR[i] = attYPR[i];

      }
      telMsgOut.panicReason = dataPacket2.panicReason;

      telMsgOut.header.stamp = ros::Time::now();

      pubTelemetry.publish(telMsgOut);
    }

    loop_rate.sleep();
  }
  printf("Done.\n");
}

