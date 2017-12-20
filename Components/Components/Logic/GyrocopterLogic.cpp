#include "GyrocopterLogic.hpp"

namespace Onboard {

GyrocopterLogic::GyrocopterLogic(BaseTimer* const timer,
                                 float onboardLogicPeriod)
  : QuadcopterLogic(timer, onboardLogicPeriod){

}

} /* namespace Onboard */
