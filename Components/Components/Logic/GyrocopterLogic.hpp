#include "QuadcopterLogic.hpp"

namespace Onboard {

class GyrocopterLogic : public QuadcopterLogic {
 public:
  GyrocopterLogic(BaseTimer* const timer,
                  float onboardLogicPeriod);

  float GetMotorSpeedCmd(unsigned i) const override {
      assert(i < 5);
      return _desMotorSpeeds[i];
    }

  void SetGyroSpeed(float gyroSpeed){
    _desMotorSpeeds[4] = gyroSpeed;
  }
 private:
  float _desMotorSpeeds[5];  //[rad/s]
};

} /* namespace Onboard */
