#include "Gyrocopter.hpp"

namespace Simulation {

Gyrocopter::Gyrocopter(
    BaseTimer* const masterTimer, double mass,
    Eigen::Matrix<double, 3, 3> inertiaMatrix, double armLength,
    Vec3d centreOfMassError, double motorMinSpeed, double motorMaxSpeed,
    double propThrustFromSpeedSqr, double propTorqueFromSpeedSqr,
    double motorTimeConst, double motorInertia, uint8_t id,
    Onboard::QuadcopterConstants::QuadcopterType quadcopterType,
    double onboardLogicPeriod,
    double gyroInertia)
      : Quadcopter<Onboard::GyrocopterLogic>(
          masterTimer, mass,
          inertiaMatrix, armLength,
          centreOfMassError, motorMinSpeed, motorMaxSpeed,
          propThrustFromSpeedSqr, propTorqueFromSpeedSqr,
          motorTimeConst, motorInertia, id,
          quadcopterType,
          onboardLogicPeriod){

  // Add the motor for the momentum wheel at the 0,0,0 position
  //TODO: verify spin direction
  Vec3d const spinDir(0, 0, 1);
  AddMotor(Vec3d(0, 0, 0), spinDir,
             Motor::PROP_CLOCKWISE, motorMinSpeed, motorMaxSpeed,
             0, 0, motorTimeConst,
             gyroInertia);
  _logic.SetGyroSpeed(200);
}

void Gyrocopter::Run(){
  Quadcopter::Run();
  _motorSpeedCommands[4] = _logic.GetGyroSpeedCmd();
}

} /* namespace Simulation */
