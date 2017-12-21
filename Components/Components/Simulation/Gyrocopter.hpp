#include "Quadcopter.hpp"

namespace Simulation {

class Gyrocopter : public Quadcopter<Onboard::GyrocopterLogic> {
 public:
  Gyrocopter(
      BaseTimer* const masterTimer, double mass,
      Eigen::Matrix<double, 3, 3> inertiaMatrix, double armLength,
      Vec3d centreOfMassError, double motorMinSpeed, double motorMaxSpeed,
      double propThrustFromSpeedSqr, double propTorqueFromSpeedSqr,
      double motorTimeConst, double motorInertia, uint8_t id,
      Onboard::QuadcopterConstants::QuadcopterType quadcopterType,
      double onboardLogicPeriod,
      double gyroInertia);
  void Run() override;
};

} /* namespace Simulation */
