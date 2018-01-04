#include "GyrocopterLogic.hpp"

namespace Onboard {

GyrocopterLogic::GyrocopterLogic(BaseTimer* const timer,
                                 float onboardLogicPeriod)
  : QuadcopterLogic(timer, onboardLogicPeriod){

  QuadcopterConstants consts(QuadcopterConstants::QuadcopterType::QC_TYPE_CF_LARGEQUAD);
  _gyroAngVelCtrl.SetParameters(consts.angVelControl_timeConst_xy,
                                consts.angVelControl_timeConst_z, consts.inertiaMatrix,
                                consts.gyroInertia, consts.gyroCorrFactor);
//  _gyroAttCtr.SetParameters(0.307f, 1.98f, 0.0431f, consts.angVelControl_timeConst_z, consts.inertiaMatrix);
  _gyroAttCtr.SetParameters(0.5033f, 0.0f, 0.1f, 0.0117f, 0.0117f);
}

void GyrocopterLogic::RunControllerExternalAcceleration() {
  //TODO: Fix inheritance so we don't have to copy and paste code
  Rotationf const estAtt = _kf.GetAttitude();



  Vec3f test = estAtt.ToRotationVector();
    printf("estAttitude2: %f %f %f\n", test.x, test.y, test.z);

    for(int i; i<1000000000; i++){}



  Vec3f const estAngVel = _kf.GetAngularVelocity();

  Vec3f const desAcc = Vec3f(_radioMessage.msg.floats[0],
                             _radioMessage.msg.floats[1],
                             _radioMessage.msg.floats[2]);
  float const desiredYawAngle = _radioMessage.msg.floats[3];

  for (int i = 0; i < 3; i++) {
    _debug[i] = desAcc[i];
  }

  Vec3f cmdProperAcc = desAcc + Vec3f(0, 0, 9.81f);

  //saturate thrust
  if (cmdProperAcc.GetNorm2() > 20) {
    cmdProperAcc *= 20 / cmdProperAcc.GetNorm2();
  }

  //apply the max tilt angle:
  if (cmdProperAcc.z < 0.5*9.8) {
    cmdProperAcc.z = 05*9.8;
  }

  //Compute total thrust, thrust direction:
  float const normCmdProperAcc = cmdProperAcc.GetNorm2();
  Vec3f const cmdThrustDir = cmdProperAcc / normCmdProperAcc;

  //this ensures that we always produce the required z-acceleration (up to some maximum)
  float const MIN_THRUST_CORR_FAC = 0.80f;
  float const thrustCorrFactor = (Rotationf(estAtt) * Vec3f(0, 0, 1)).z;
  float const thrustCorrFactorSaturated =
      thrustCorrFactor < MIN_THRUST_CORR_FAC ?
          MIN_THRUST_CORR_FAC : thrustCorrFactor;
  float const outCmdThrust = double(normCmdProperAcc / thrustCorrFactorSaturated);

  //Construct the attitude that would match this desired thrust direction
  Rotationf cmdAtt;

  Vec3f const e3(0, 0, 1);
  const float cosAngle = cmdThrustDir.Dot(e3);
  float angle;
  if (cosAngle >= (1 - 1e-12f)) {
    angle = 0;
  } else if (cosAngle <= -(1 - 1e-12f)) {
    angle = float(M_PI);
  } else {
    angle = acosf(cosAngle);  //magnitude of desired rotation
  }
  Vec3f rotAx = e3.Cross(cmdThrustDir);
  const float n = rotAx.GetNorm2();
  if (n < 1e-6f) {
    cmdAtt = Rotationf::Identity();
  } else {
    cmdAtt = Rotationf::FromRotationVector(rotAx * (angle / n));
  }

  //yaw angle
  Rotationf cmdAttYawed = cmdAtt
      * Rotationf::FromRotationVector(Vec3f(0, 0, desiredYawAngle));

  Vec3f const desTorque = _gyroAttCtr.GetDesiredTorques(cmdAttYawed, estAtt, estAngVel);

  _mixer.GetMotorForces(outCmdThrust * _mass, desTorque,
                        _desMotorForcesForTelemetry);
  //convert forces to speeds
  for (int i = 0; i < 4; i++) {
    _desMotorSpeeds[i] = _mixer.PropellerSpeedFromThrust(
        _desMotorForcesForTelemetry[i]);
  }

  return;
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
