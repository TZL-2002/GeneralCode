/* A simple simulator for a single quadcopter.
 *
 */

#include <memory>
#include <Eigen/Dense>

#include "Common/Time/ManualTimer.hpp"
#include "Components/Simulation/Quadcopter.hpp"
#include "Components/Simulation/UWBNetwork.hpp"
#include "Components/Simulation/CommunicationsDelay.hpp"

#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/QuadcopterController.hpp"

#include <fstream>

using namespace std;
using namespace Offboard;

template<typename Real>
string toCSV(const Vec3<Real> v) {
  stringstream ss;
  ss << v.x << "," << v.y << "," << v.z << ",";
  return ss.str();
}

int main(void) {

  /*Test radio protocol:
   float const increment = 1e-6;
   float val = -RadioTypes::RadioMessageDecoded::MAX_VAL_CMD_ANG_RATES;
   float maxErr = 0;
   while(true){
   uint8_t rawMsg[32];
   RadioTypes::RadioMessageDecoded::CreateLowLevelCommand(0, 0,
   float(0),
   Vec3f(val, 0, 0),
   rawMsg);


   RadioTypes::RadioMessageDecoded decode = RadioTypes::RadioMessageDecoded(rawMsg);

   float err = fabs(decode.floats[1] - val);
   if(err > maxErr){
   printf("val = %.5f -> %.5f, err = %.5f\n", val, decode.floats[1], err);
   maxErr = err;
   }

   val += increment;

   if(val > RadioTypes::RadioMessageDecoded::MAX_VAL_CMD_ANG_RATES){
   break;
   }
   }
   printf("Done.\n");
   return 0;
   */

  ////////////////////////////////////////////
  //Basic timing:
  const double dt = 1.0 / 250.0;  //run the simulation at this rate

  const double endTime = 10.0f;  //[s]
  ManualTimer simTimer;

  //Create the quadcopter:
  double const mass = 0.038;  //[kg]
  double const inertia_xx = 16e-6;  //[kg.m*2]
  double const inertia_yy = inertia_xx;  //[kg.m*2]
  double const inertia_zz = 29e-6;  //[kg.m*2]
  double armLength = 46e-3;  //[m]
  double motorMinSpeed = 0;  //rad/s
  double motorMaxSpeed = 2700;  //rad/s
  double propThrustFromSpeedSqr = (3.58e-8);  //N/(rad/s)**2
  double propTorqueFromSpeedSqr = propThrustFromSpeedSqr * 0.005964552;
  double motorTimeConst = 0.040;  //totally made up.
  double motorInertia = 4.2e-8;

  Vec3d centreOfMassError = Vec3d(1e-3, 0, 0);

  uint8_t vehicleId = 1;  //For UWB network, commands, etc.
  Onboard::QuadcopterConstants::QuadcopterType quadcopterType = Onboard::QuadcopterConstants::QC_TYPE_CF_STANDARD;

  //Mocap system:
  double const periodMocapSystem = 1.0 / 100.0;  //[s] time between mocap measurments
  double const periodOffboardMainLoop = 1.0 / 50.0;  //[s] time between offboard main loop runs

  double const timeDelayOffboardControlLoop = 0.10;  //[s] TODO: we should measure this!

  //noise in the UWB system:
  double uwbNoiseStdDev = 50e-3;  //[m]
  double uwbOutlierProb = 0.01;
  double uwbOutlierStdDev = 10;  //[m]

  Eigen::Matrix<double, 3, 3> inertiaMatrix;
  inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;

  std::shared_ptr<Simulation::Quadcopter> quad;
  quad.reset(
      new Simulation::Quadcopter(&simTimer, mass, inertiaMatrix, armLength,
                                 centreOfMassError, motorMinSpeed,
                                 motorMaxSpeed, propThrustFromSpeedSqr,
                                 propTorqueFromSpeedSqr, motorTimeConst,
                                 motorInertia, vehicleId, quadcopterType));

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

  //Offboard estimation / control code:
  shared_ptr < MocapStateEstimator > est;
  est.reset(new MocapStateEstimator(&simTimer, vehicleId));
  QuadcopterController ctrl;

  bool useMocapEstimator = true;
  //create an initial error:
  Vec3d const initErrPos = Vec3d(0, 0, 0);
  Rotationd const initErrAtt = Rotationd::FromEulerYPR(0 * M_PI / 180.0,
                                                       0 * M_PI / 180.0, 0);

  //where we want the quadcopter to fly to:
  Vec3d desiredPosition(0, 0, 1.5);
  double posAmpl = 0.0;  //[m]
  double posFreq = 1.0;  //[rad/s]

  //file for logging:
  ofstream logfile;
  logfile.open("Logs/Simulation.csv");

  printf("Starting simulation\n");
  Timer t(&simTimer);
  double periodPrintStatus = 1.0;  //[s]

  quad->SetPosition(initErrPos);
  quad->SetAttitude(initErrAtt);

  Simulation::CommunicationsDelay<RadioTypes::RadioMessageDecoded::RawMessage> cmdRadioChannel(
      &simTimer, timeDelayOffboardControlLoop);

  Timer timerPrint(&simTimer);
  Timer timerMocap(&simTimer);
  Timer timerOffboardMainLoop(&simTimer);

  while (t.GetSeconds<double>() < endTime) {
    //want to fly a sinusoid:
    desiredPosition.x = posAmpl * sin(posFreq * t.GetSeconds<double>());
    quad->Run();
    uwbNetwork->Run();
    simTimer.AdvanceMicroSeconds(uint64_t(dt * 1e6));

    if (timerPrint.GetSeconds<double>() > periodPrintStatus) {
      timerPrint.AdjustTimeBySeconds(-periodPrintStatus);
      printf("Current sim time = %fs\n", t.GetSeconds<double>());
    }

    if (timerMocap.GetSeconds<double>() > periodMocapSystem) {
      //simulate mocap packets over the network
      timerMocap.AdjustTimeBySeconds(-periodMocapSystem);
      Vec3d measPos(quad->GetPosition());
      Rotationd measAtt(quad->GetAttitude());
      est->UpdateWithMeasurement(measPos, measAtt);
    }

    if (timerOffboardMainLoop.GetSeconds<double>() > periodOffboardMainLoop) {
      //Simulate the offboard main loop
      timerOffboardMainLoop.AdjustTimeBySeconds(-periodOffboardMainLoop);

      //Publish the commands:
      RadioTypes::RadioMessageDecoded::RawMessage rawMsg;
      if (useMocapEstimator) {
        MocapStateEstimator::MocapEstimatedState estState = est->GetPrediction(
            0);

        if (0) {
          //FIXME: fake the estimator
          estState.pos = quad->GetPosition();
          estState.vel = quad->GetVelocity();
          estState.att = quad->GetAttitude();
          estState.angVel = quad->GetAngularVelocity();
        }

        Vec3d cmdAngVel;
        double cmdThrust;
        ctrl.Run(estState.pos, estState.vel, estState.att, desiredPosition,
                 Vec3d(0, 0, 0), Vec3d(0, 0, 0), cmdAngVel, cmdThrust);

        RadioTypes::RadioMessageDecoded::CreateRatesCommand(vehicleId, 0,
                                                            float(cmdThrust),
                                                            Vec3f(cmdAngVel),
                                                            rawMsg.raw);
      } else {
        RadioTypes::RadioMessageDecoded::CreatePositionCommand(vehicleId, 0,
                                                               desiredPosition,
                                                               rawMsg.raw);
      }
      //add message to command radio queue
      cmdRadioChannel.AddMessage(rawMsg);
    }

    //Check if we have a new message to transmit:
    if (cmdRadioChannel.HaveNewMessage()) {
      quad->SetCommandRadioMsg(cmdRadioChannel.GetMessage());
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
    if (useMocapEstimator) {
      MocapStateEstimator::MocapEstimatedState estState = est->GetPrediction(0);
      pos = estState.pos;
      vel = estState.vel;
      att = estState.att;
      angVel = estState.angVel;
    } else {
      quad->GetEstimate(pos, vel, att, angVel);
    }
    logfile << toCSV(pos);
    logfile << toCSV(vel);
    logfile << toCSV(att.ToEulerYPR());
    logfile << toCSV(angVel);

    //desired position:
    logfile << toCSV(desiredPosition);

    logfile << "\n";
  }
  printf("Done.\n");
  logfile.close();
}

