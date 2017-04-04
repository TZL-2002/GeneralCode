/* A simple simulator for a single quadcopter.
 *
 */

#include <memory>
#include <Eigen/Dense>

#include "Common/Time/ManualTimer.hpp"
#include "Components/Simulation/Quadcopter.hpp"
#include "Components/Simulation/UWBNetwork.hpp"

#include <fstream>

using namespace std;

template<typename Real>
string toCSV(const Vec3<Real> v) {
  stringstream ss;
  ss << v.x << "," << v.y << "," << v.z << ",";
  return ss.str();
}

int main(void) {
  //Basic timing:
  const double dt = 1.0/250.0;  //run the simulation at this rate

  const double endTime = 10.0f;  //[s]
  ManualTimer simTimer;

  //Create the quadcopter:
  double const mass = 0.032;  //[kg]
  double const inertia_xx = 2.94e-5;//16e-6;  //[kg.m*2]
  double const inertia_yy = inertia_xx;  //[kg.m*2]
  double const inertia_zz = 5.88e-5;//29e-6;  //[kg.m*2]
  double armLength = 46e-3;  //[m]
  double motorMinSpeed = 400;  //rad/s
  double motorMaxSpeed = 2700;  //rad/s
  double propThrustFromSpeedSqr = (2.42e-8);  //N/(rad/s)**2
  double propTorqueFromSpeedSqr = propThrustFromSpeedSqr * 0.005964552;
  double motorTimeConst = 0.0040;  //totally made up.
  double motorInertia = 4.2e-8;

  uint8_t quadId = 1;  //for the UWB network

  //Command radio msgs
  double const commandRadioPeriod = 1.0/50.0;  //[s], Rate at which we send commands to the vehicle

  //noise in the UWB system:
  double uwbNoiseStdDev = 50e-3;  //[m]
  double uwbOutlierProb = 0.01;
  double uwbOutlierStdDev = 10;  //[m]

  Eigen::Matrix<double, 3, 3> inertiaMatrix;
  inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;

  std::shared_ptr<Simulation::Quadcopter> quad;
  quad.reset(
      new Simulation::Quadcopter(&simTimer, mass, inertiaMatrix, armLength,
                                 motorMinSpeed, motorMaxSpeed,
                                 propThrustFromSpeedSqr, propTorqueFromSpeedSqr,
                                 motorTimeConst, motorInertia, quadId));

  //create an initial error:
  Vec3d const initErrPos = Vec3d(1, 0, 0);
  Rotationd const initErrAtt = Rotationd::FromEulerYPR(0 * M_PI / 180.0,
                                                       0 * M_PI / 180.0, 0);
  quad->SetPosition(initErrPos);
  quad->SetAttitude(initErrAtt);

  //Create other UWB objects:
  double const uwbNetworkRangingPeriod = 1.0 / 100;  //[s], runs at approx. 100Hz.

  //Create some static UWB radios (Ids = 2,3,4)
  std::vector<std::shared_ptr<Simulation::UWBRadio> > staticRadios;

  std::shared_ptr<Simulation::UWBRadio> r2, r3, r4;
  r2.reset(new Simulation::UWBRadio(&simTimer, 2));
  r2->SetPosition(Vec3d(10, 0, 0));
  r3.reset(new Simulation::UWBRadio(&simTimer, 3));
  r3->SetPosition(Vec3d(0, 10, 0));
  r4.reset(new Simulation::UWBRadio(&simTimer, 4));
  r4->SetPosition(Vec3d(0, 0, 10));

  //add all radios to the network
  std::shared_ptr<Simulation::UWBNetwork> uwbNetwork;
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
  double posFreq = 1.0;  //[rad/s]

  //file for logging:
  ofstream logfile;
  logfile.open("Logs/Simulation.csv");

  printf("Starting simulation\n");
  Timer t(&simTimer);
  double nextPrintTime = 0;

  Timer cmdRadioTimer(&simTimer);
  while (t.GetSeconds<double>() < endTime) {
    //want to fly a sinusoid:
    desPos.x = posAmpl * sin(posFreq * t.GetSeconds<double>());
    quad->Run();
    uwbNetwork->Run();
    simTimer.AdvanceMicroSeconds(uint64_t(dt * 1e6));

    if (t.GetSeconds<double>() > nextPrintTime) {
      nextPrintTime += 1;
      printf("Current sim time = %fs\n", t.GetSeconds<double>());
    }

    if(cmdRadioTimer.GetSeconds<double>() > commandRadioPeriod ){
      cmdRadioTimer.Reset();
      RadioTypes::RadioMessageDecoded msg;
      msg.targetId = quadId;
      msg.type = RadioTypes::positionCommand;
      msg.floats[0] = float(desPos[0])/float(RadioTypes::RadioMessageDecoded::RADIO_POS_MSG_SCALE);
      msg.floats[1] = float(desPos[1])/float(RadioTypes::RadioMessageDecoded::RADIO_POS_MSG_SCALE);
      msg.floats[2] = float(desPos[2])/float(RadioTypes::RadioMessageDecoded::RADIO_POS_MSG_SCALE);
      msg.floats[3] = 0.0f;
      msg.flags = 0;
      quad->SetCommandRadioMsg(msg);
    }
    //Write the simulation state to a file:
    logfile << t.GetSeconds<double>() << ",";
    logfile << toCSV(quad->GetPosition());
    logfile << toCSV(quad->GetVelocity());
    logfile << toCSV(quad->GetAttitude().ToEulerYPR());
    logfile << toCSV(quad->GetAngularVelocity());
    logfile << quad->GetMotorForce(0) << ",";
    logfile << quad->GetMotorForce(1) << ",";
    logfile << quad->GetMotorForce(2) << ",";
    logfile << quad->GetMotorForce(3) << ",";

    //estimator state:
    Vec3f pos;
    Vec3f vel;
    Rotationf att;
    Vec3f angVel;
    quad->GetEstimate(pos, vel, att, angVel);
    logfile << toCSV(pos);
    logfile << toCSV(vel);
    logfile << toCSV(att.ToEulerYPR());
    logfile << toCSV(angVel);

    //desired position:
    logfile << toCSV(desPos);

    logfile << "\n";
  }
  printf("Done.\n");
  logfile.close();
}

