#include "QuadcopterLogic.hpp"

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
  float _gyroSpeed;  //[rad/s]
};

} /* namespace Onboard */
