#include "QuadcopterLogic.hpp"
#include "Components/Logic/GyrocopterAngularVelocityController.hpp"
#include "Components/Logic/GyrocopterAttitudeController.hpp"

namespace Onboard {

class GyrocopterLogic : public QuadcopterLogic {
 public:
  GyrocopterLogic(BaseTimer* const timer,
                  float onboardLogicPeriod);

  float GetGyroSpeedCmd() const {
    return _gyroSpeed;
  }

  void SetGyroSpeed(float gyroSpeed){
    _gyroSpeed = gyroSpeed;
  }

 private:
  void RunControllerExternalAcceleration() override;
  void RunControllerExternalRatesControl() override;

  GyrocopterAngularVelocityController _gyroAngVelCtrl;
  GyrocopterAttitudeController _gyroAttCtr;

  float _gyroSpeed;  //[rad/s]
};

} /* namespace Onboard */
