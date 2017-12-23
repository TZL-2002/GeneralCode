#include "GyrocopterLogic.hpp"

namespace Onboard {

GyrocopterLogic::GyrocopterLogic(BaseTimer* const timer,
                                 float onboardLogicPeriod)
  : QuadcopterLogic(timer, onboardLogicPeriod){

  QuadcopterConstants consts(QuadcopterConstants::QuadcopterType::QC_TYPE_CF_LARGEQUAD);
  _gyroAngVelCtrl.SetParameters(consts.angVelControl_timeConst_xy,
                                consts.angVelControl_timeConst_z, consts.inertiaMatrix,
                                consts.gyroInertia, consts.gyroCorrFactor);

}

void GyrocopterLogic::RunControllerExternalRatesControl() {
  Vec3f const estAngVel = _kf.GetAngularVelocity();

  float totalNormThrust = _radioMessage.msg.floats[0];
  Vec3f desAngVel = Vec3f(_radioMessage.msg.floats[1],
                          _radioMessage.msg.floats[2],
                          _radioMessage.msg.floats[3]);

  _debug[0] = totalNormThrust;
  _debug[1] = desAngVel[0];
  _debug[2] = desAngVel[1];

  Vec3f const desTorque = _gyroAngVelCtrl.GetDesiredTorques(desAngVel, estAngVel, _gyroSpeed);

  _mixer.GetMotorForces(totalNormThrust * _mass, desTorque,
                        _desMotorForcesForTelemetry);
  //convert forces to speeds
  for (int i = 0; i < 4; i++) {
    _desMotorSpeeds[i] = _mixer.PropellerSpeedFromThrust(
        _desMotorForcesForTelemetry[i]);
  }

  return;
}

} /* namespace Onboard */
