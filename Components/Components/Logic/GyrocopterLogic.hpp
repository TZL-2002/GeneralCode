#include "QuadcopterLogic.hpp"
#include "Components/Logic/GyrocopterAngularVelocityController.hpp"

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
  void RunControllerExternalRatesControl() override;

  GyrocopterAngularVelocityController _gyroAngVelCtrl;

  float _gyroSpeed;  //[rad/s]
};

} /* namespace Onboard */
