/* A simple simulator.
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

#include "hiperlab_rostools/mocap_output.h"
#include "hiperlab_rostools/simulator_truth.h"
#include "hiperlab_rostools/radio_command.h"
#include "hiperlab_rostools/telemetry.h"

using namespace std;

mutex cmdRadioChannelMutex;  //protect against concurrency problems

struct SimVehicle {
  struct {
    shared_ptr<
        Simulation::CommunicationsDelay<
            RadioTypes::RadioMessageDecoded::RawMessage> > queue;
  } cmdRadioChannel;

  shared_ptr<ros::Subscriber> subRadioCmd;
  shared_ptr<ros::Publisher> pubSimTruth;
  shared_ptr<ros::Publisher> pubMoCap;
  shared_ptr<ros::Publisher> pubTelemetry;
  int id;

  shared_ptr<Simulation::SimulationObject6DOF> vehicle;
  int *tmp;
};

std::vector<shared_ptr<SimVehicle> > vehicles;

void callbackRadioCmd(const hiperlab_rostools::radio_command& msg) {
  for (auto v : vehicles) {
    if (v->id != msg.vehicleID) {
      continue;
    }

    //this is ours:
    std::lock_guard<std::mutex> guard(cmdRadioChannelMutex);
    //todo: should be a nicer way to do this, using e.g. memcpy...
    RadioTypes::RadioMessageDecoded::RawMessage rawMsg;
    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      rawMsg.raw[i] = msg.raw[i];
    }
    v->cmdRadioChannel.queue->AddMessage(rawMsg);
    break;
  }
  return;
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

  int numVehicles = argc - 1;
  if (numVehicles < 1) {
    cout << "ERROR: Must specify at least one vehicle ID\n";
    cout
        << "\t You can input a list of vehicle IDs, and the simulator will spawn many vehicles.\n";
    return -1;
  }

  ros::init(argc, argv, "simulator");
  ros::NodeHandle n;

  for (unsigned i = 0; i < numVehicles; i++) {
    int const vehicleId = atol(argv[1 + i]);
    if (vehicleId <= 0 || vehicleId > 255) {
      cout << "\n\n\n";
      cout << "ERROR: invalid vehicle ID <" << argv[1 + i] << ">\n";
      return -1;
    }

    shared_ptr<SimVehicle> v;
    v.reset(new SimVehicle());
    v->id = vehicleId;
    v->subRadioCmd.reset(
        new ros::Subscriber(
            n.subscribe("radio_command" + std::to_string(vehicleId), 1,
                        callbackRadioCmd)));

    v->pubSimTruth.reset(
        new ros::Publisher(
            n.advertise<hiperlab_rostools::simulator_truth>(
                "simulator_truth" + std::to_string(vehicleId), 1)));
    v->pubMoCap.reset(
        new ros::Publisher(
            n.advertise<hiperlab_rostools::mocap_output>(
                "mocap_output" + std::to_string(vehicleId), 1)));
    v->pubTelemetry.reset(
        new ros::Publisher(
            n.advertise<hiperlab_rostools::telemetry>(
                "telemetry" + std::to_string(vehicleId), 1)));

    vehicles.push_back(v);
  }

////////////////////////////////////////////////////////////////
//Simulator setup
////////////////////////////////////////////////////////////////
//Basic timing:
  const double frequencySimulation = 500.0;  //run the simulation at this rate
  const double frequencyMocapOutput = 200;  //[s] Ideally, 1/mocapOuptputFreq is a constant multiple of 1/frequencySimulation.
  const double frequencyTelemetry = 100;  //[s] Ideally, 1/mocapOuptputFreq is a constant multiple of 1/frequencySimulation.
  const double periodOnboardLogic = 1.0 / frequencySimulation; //[s] Run the onboard logic at this rate

  const double endTime = 10.0f;  //[s]
  HardwareTimer simTimer;

//The communication transport delay:
  double const timeDelayOffboardControlLoop = 20e-3;  //[s] TODO: we should measure this!

  //noise in the UWB system:
  double uwbNoiseStdDev = 50e-3;  //[m]
  double uwbOutlierProb = 0.01;
  double uwbOutlierStdDev = 10;  //[m]

  for (auto v : vehicles) {
    //create the vehicles
    Onboard::QuadcopterConstants::QuadcopterType quadcopterType =
        Onboard::QuadcopterConstants::GetVehicleTypeFromID(v->id);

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

    Eigen::Matrix<double, 3, 3> inertiaMatrix;
    inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;

    //drag coefficients
    Vec3d linDragCoeffB = Vec3d(vehConsts.linDragCoeffBx,
                                vehConsts.linDragCoeffBy,
                                vehConsts.linDragCoeffBz);



    std::shared_ptr<Onboard::QuadcopterLogic> logic =
       std::make_shared<Onboard::QuadcopterLogic>(&simTimer, float(periodOnboardLogic));

    v->vehicle.reset(
        new Simulation::Quadcopter(&simTimer,
                                   mass, inertiaMatrix, armLength,
                                   centreOfMassError, motorMinSpeed,
                                   motorMaxSpeed, propThrustFromSpeedSqr,
                                   propTorqueFromSpeedSqr, motorTimeConst,
                                   motorInertia, linDragCoeffB, v->id, quadcopterType,
                                   logic, periodOnboardLogic));

    v->tmp = new int(5);

    //create an initial error:
    double maxDistAlongAxis = 1.5;
    double minSpacing = 0.5;
    int NN = int(maxDistAlongAxis / minSpacing + 0.5);

    int ix = v->id % (2 * NN) - NN;
    int iy = v->id / (2 * NN) - NN;

    double initPosx = ix * minSpacing;
    double initPosy = iy * minSpacing;
    Vec3d const initErrPos = Vec3d(initPosx, initPosy, 0);
    Rotationd const initErrAtt = Rotationd::FromEulerYPR(0 * M_PI / 180.0,
                                                         0 * M_PI / 180.0, 0);

    cout << "Adding vehicle #" << int(v->id) << "at <" << toCSV(initErrPos)
         << ">\n";
    v->vehicle->SetPosition(initErrPos);
    v->vehicle->SetAttitude(initErrAtt);

    v->cmdRadioChannel.queue.reset(
        new Simulation::CommunicationsDelay<
            RadioTypes::RadioMessageDecoded::RawMessage>(
            &simTimer, timeDelayOffboardControlLoop));
  }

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

  for (auto v : vehicles) {
    if (v->vehicle->GetRadio()) {
      uwbNetwork->AddRadio(v->vehicle->GetRadio());
    }
    //Tell the vehicle firmware about the radios:
    v->vehicle->AddUWBRadioTarget(r2->GetId(), r2->GetPosition());
    v->vehicle->AddUWBRadioTarget(r3->GetId(), r3->GetPosition());
    v->vehicle->AddUWBRadioTarget(r4->GetId(), r4->GetPosition());
  }

//where we want the quadcopter to fly to:
  Vec3d desPos(0, 0, 1.5);
  double posAmpl = 1.0;  //[m]
  double posFreq = 0.0;  //[rad/s]

  cout << "Starting simulation\n";
  Timer t(&simTimer);
  double timePrintNextInfo = 0;

  double timePublishNextMocap = 0;
  double timePublishNextTelemetry = 0;

  ros::Rate loop_rate(frequencySimulation);

  Timer cmdRadioTimer(&simTimer);
  //where we want the quadcopter to fly to:
  while (ros::ok()) {
    ros::spinOnce();
    //want to fly a sinusoid:
    desPos.x = posAmpl * sin(posFreq * t.GetSeconds<double>());
    for (auto v : vehicles) {
      v->vehicle->Run();
    }
    uwbNetwork->Run();

    if (t.GetSeconds<double>() > timePrintNextInfo) {
      timePrintNextInfo += 1;
      cout << "Current sim time = " << int(t.GetSeconds<double>() + 0.5)
           << "s; ";
      for (auto v : vehicles) {
        cout << "(" << v->id << ") pos = <" << toCSV(v->vehicle->GetPosition())
            << ">";
      }
      cout << "\n";
    }

    {
      //see if there are any new radio messages. We put this in {braces} for the scoped mutex trick

      for (auto v : vehicles) {
        std::lock_guard<std::mutex> guard(cmdRadioChannelMutex);
        if (v->cmdRadioChannel.queue->HaveNewMessage()) {

          v->vehicle->SetCommandRadioMsg(
              v->cmdRadioChannel.queue->GetMessage());
        }
      }
    }

    if (t.GetSeconds<double>() > timePublishNextMocap) {
      timePublishNextMocap += 1 / frequencyMocapOutput;

      for (auto v : vehicles) {
        hiperlab_rostools::mocap_output mocapOutMsg;
        mocapOutMsg.header.stamp = ros::Time::now();

        mocapOutMsg.vehicleID = v->id;

        //TODO: noise!
        Vec3d measPos = v->vehicle->GetPosition();
        Rotationd measAtt = v->vehicle->GetAttitude();

        mocapOutMsg.posx = measPos.x;
        mocapOutMsg.posy = measPos.y;
        mocapOutMsg.posz = measPos.z;

        mocapOutMsg.attq0 = measAtt[0];
        mocapOutMsg.attq1 = measAtt[1];
        mocapOutMsg.attq2 = measAtt[2];
        mocapOutMsg.attq3 = measAtt[3];

        measAtt.ToEulerYPR(mocapOutMsg.attyaw, mocapOutMsg.attpitch,
                           mocapOutMsg.attroll);

        v->pubMoCap->publish(mocapOutMsg);

        //Publish also the simulation truth:
        hiperlab_rostools::simulator_truth simTruthMsg;
        simTruthMsg.header.stamp = ros::Time::now();
        simTruthMsg.posx = v->vehicle->GetPosition().x;
        simTruthMsg.posy = v->vehicle->GetPosition().y;
        simTruthMsg.posz = v->vehicle->GetPosition().z;

        simTruthMsg.velx = v->vehicle->GetVelocity().x;
        simTruthMsg.vely = v->vehicle->GetVelocity().y;
        simTruthMsg.velz = v->vehicle->GetVelocity().z;

        simTruthMsg.attq0 = v->vehicle->GetAttitude()[0];
        simTruthMsg.attq1 = v->vehicle->GetAttitude()[1];
        simTruthMsg.attq2 = v->vehicle->GetAttitude()[2];
        simTruthMsg.attq3 = v->vehicle->GetAttitude()[3];
        v->vehicle->GetAttitude().ToEulerYPR(simTruthMsg.attyaw,
                                             simTruthMsg.attpitch,
                                             simTruthMsg.attroll);

        simTruthMsg.angvelx = v->vehicle->GetAngularVelocity().x;
        simTruthMsg.angvely = v->vehicle->GetAngularVelocity().y;
        simTruthMsg.angvelz = v->vehicle->GetAngularVelocity().z;

        v->pubSimTruth->publish(simTruthMsg);
      }
    }

    if (t.GetSeconds<double>() > timePublishNextTelemetry) {
      //Telemetry message
      timePublishNextTelemetry += 1 / frequencyTelemetry;

      for (auto v : vehicles) {
        hiperlab_rostools::telemetry telMsgOut;
        //Fill out the telemetry package
        TelemetryPacket::data_packet_t dataPacketRaw1, dataPacketRaw2;
        v->vehicle->GetTelemetryDataPackets(dataPacketRaw1, dataPacketRaw2);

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

        v->pubTelemetry->publish(telMsgOut);
      }
    }

    loop_rate.sleep();
  }
  cout << "Done.\n";
}

