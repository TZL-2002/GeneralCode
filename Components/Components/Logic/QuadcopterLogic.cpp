#include "Components/Logic/QuadcopterLogic.hpp"

using namespace Onboard;

void QuadcopterLogic::Initialise() {
  //control (tuning) parameters:
  const float posControl_natFreq = 2.0f;
  const float posControl_damping = 0.7f;

  const float attControl_timeConst_xy = 0.1f;  //TODO??
  const float attControl_timeConst_z = 1.0f;  //TODO??

  const float angVelControl_timeConst_xy = 0.03f;  //TODO??
  const float angVelControl_timeConst_z = 0.5f;  //TODO??

  //physical constants:
  _mass = 0.028f;  //CF
  const float angVelControl_inertia_xx = 16e-6f;  //CF
  const float angVelControl_inertia_zz = 29e-6f;  //CF

  const float quadArmLength = 46e-3f;  //CF [m]
  const float propellerThrustFromSpeedSqr = 6.8181e-8f;  //[N/(rad/s)**2]
  const float propellerTorqueFromThrust = 0.005964f;  //[N.m/N]
  const int prop0SpinDir = 1;  //prop zero spins upwards

  _posCtrl.SetParameters(posControl_natFreq, posControl_damping);
  _attCtr.SetParameters(attControl_timeConst_xy, attControl_timeConst_z);
  _angVelCtrl.SetParameters(angVelControl_timeConst_xy,
                            angVelControl_timeConst_z, angVelControl_inertia_xx,
                            angVelControl_inertia_zz);
  _mixer.SetParameters(quadArmLength, propellerThrustFromSpeedSqr,
                       propellerTorqueFromThrust, prop0SpinDir);

  _timer.Reset();

  _state = FS_FULLY_AUTONOMOUS;

  _cycleCounter = 0;
}

void QuadcopterLogic::Run() {
  _cycleCounter++;
  //Quadcopter main loop

  //use the battery measurement data, if relevant
  //TODO
  _battMeas.isNew = false;

  //update the estimator
  if(_uwbRangeMeas.isNew){
    _uwbRangeMeas.isNew = false;
    //@Saman: you could now pass this range to a localizer, or estimator, for example.

    //printf("[cycle=%d] New radio measurement from %d, at range = %fm\n", _cycleCounter, _uwbRangeMeas.targetId, _uwbRangeMeas.range);

    //set up next ranging:
    _nextRangingTargetIdx = (_nextRangingTargetIdx+1)%_numRangingTargets;
  }
  //TODO

  //Safety checks:
  //TODO: check whether we're getting radio updates

  bool unsafeState = false;
  if (_estPos.z < -1.0f) {
//    	unsafeState = true;
  }
  //TODO: More state safety checks

  if (unsafeState) {
    if (_state != FS_PANIC) {
      printf("Panic!\n");
    }

    _state = FS_PANIC;
  }

  //Run the controller
  if (FS_PANIC == _state) {
    for (int i = 0; i < 4; i++) {
      _desMotorSpeeds[i] = 0;
    }
    return;
  }

  //parse incoming communications, update state
  //TODO

  //Run the controller
  Vec3f const desPos(0, 0, 1.5f);

  Vec3f const desAcc = _posCtrl.GetDesAcceleration(_estPos, _estVel, desPos);

  Vec3f const desProperAcc = desAcc + Vec3f(0, 0, 9.81f);
  //Compute total thrust, thrust direction:
  const float totalNormThrust = desProperAcc.GetNorm2();
  Vec3f const desThrustDir = desProperAcc / totalNormThrust;

  //Construct the attitude that would match this desired thrust direction
  Rotationf desAtt;
  {
    Vec3f const e3(0, 0, 1);
    const float angle = acosf(desThrustDir.Dot(e3));  //magnitude of desired rotation
    Vec3f rotAx = e3.Cross(desThrustDir);
    const float n = rotAx.GetNorm2();
    if (n < 1e-6f) {
      desAtt = Rotationf::Identity();
    } else {
      desAtt = Rotationf::FromRotationVector(rotAx * (angle / n));
    }
  }

  Vec3f const desAngVel = _attCtr.GetDesiredAngularVelocity(desAtt, _estAtt);
  Vec3f const desTorque = _angVelCtrl.GetDesiredTorques(desAngVel, _estAngVel);

  float desMotorForces[4];
  _mixer.GetMotorForces(totalNormThrust * _mass, desTorque, desMotorForces);
  //convert forces to spees
  for (int i = 0; i < 4; i++) {
    _desMotorSpeeds[i] = _mixer.PropellerSpeedFromThrust(desMotorForces[i]);
  }

  return;
}

//void QuadcopterLogic::GetMotorForces()
//{
//	//TODO: in simulation, do nothing, in reality, output over UORB
//}
