#include "QuadcopterController.hpp"

using namespace Offboard;

QuadcopterController::QuadcopterController() {
  //control (tuning) parameters:
  const float posControl_natFreq = 1.0f;
  const float posControl_damping = 0.7f;
  const float posControl_integral = 0.5;

  const float attControl_timeConst_xy = 0.300f;
  const float attControl_timeConst_z = 0.6f;

  _posCtrl.SetParameters(posControl_natFreq, posControl_damping, posControl_integral);
  _attCtr.SetParameters(attControl_timeConst_xy, attControl_timeConst_z);
}

void QuadcopterController::Run(float dt, Vec3d const curPos, Vec3d const curVel,
                               Rotationd const curAtt, Vec3d const desPos,
                               Vec3d const desVel, Vec3d const desAcc,
                               Vec3d &outCmdAngVel,
                               double &outCmdThrust) {
  //Run the controller
  Vec3f const cmdAcc = _posCtrl.GetDesAcceleration(dt, Vec3f(curPos), Vec3f(curVel),
                                                   Vec3f(desPos), Vec3f(desVel),
                                                   Vec3f(desAcc));

  Vec3f const cmdProperAcc = cmdAcc + Vec3f(0, 0, 9.81f);
  //Compute total thrust, thrust direction:
  float const normCmdProperAcc = cmdProperAcc.GetNorm2();
  Vec3f const cmdThrustDir = cmdProperAcc / normCmdProperAcc;

  //this ensures that we always produce the required z-acceleration (up to some maximum)
  float const MIN_THRUST_CORR_FAC = 0.80f;
  float const thrustCorrFactor = (Rotationf(curAtt) * Vec3f(0, 0, 1)).z;
  float const thrustCorrFactorSaturated =
      thrustCorrFactor < MIN_THRUST_CORR_FAC ?
          MIN_THRUST_CORR_FAC : thrustCorrFactor;
  outCmdThrust = double(normCmdProperAcc / thrustCorrFactorSaturated);

  //Construct the attitude that would match this desired thrust direction
  Rotationf cmdAtt;

  Vec3f const e3(0, 0, 1);
  const float cosAngle = cmdThrustDir.Dot(e3);
  float angle;
  if (cosAngle >= (1-1e-12f)) {
    angle = 0;
  } else if (cosAngle <= -(1-1e-12f)) {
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

  outCmdAngVel = Vec3d(_attCtr.GetDesiredAngularVelocity(cmdAtt, Rotationf(curAtt)));
}
