#pragma once

namespace Onboard {

//Takes desired total angular velocity,
class QuadcopterMixer {
 public:
  //prop0SpinDir is +1 if the prop FR spins upwards
  QuadcopterMixer()
      : _l(0),
        _kt(0),
        _kf(0) {
    //nothing here
  }

  void SetParameters(float armLength, float propellerThrustFromSpeedSqr,
                     float propellerTorqueFromThrust, int prop0SpinDir) {
    _l = armLength;
    _kt = (-prop0SpinDir) * propellerTorqueFromThrust;
    _kf = propellerThrustFromSpeedSqr;
  }

  void GetMotorForces(const float desTotalForce, const Vec3f desTorque,
                      float desMotorForcesOut[4]) {
    desMotorForcesOut[0] = -desTorque.y / (2 * _l) + desTorque.z / (4 * _kt)
        + desTotalForce / 4;
    desMotorForcesOut[1] = desTorque.x / (2 * _l) - desTorque.z / (4 * _kt)
        + desTotalForce / 4;
    desMotorForcesOut[2] = desTorque.y / (2 * _l) + desTorque.z / (4 * _kt)
        + desTotalForce / 4;
    desMotorForcesOut[3] = -desTorque.x / (2 * _l) - desTorque.z / (4 * _kt)
        + desTotalForce / 4;
    //todo: smart saturation?
    return;
  }

  float PropellerSpeedFromThrust(float thrust) const {
    return sqrtf(thrust / _kf);
  }

 private:
  float _l;  //distance from COM to propeller centre
  float _kt;  //prop torque constant, [N.m/N]
  float _kf;  //prop force constant, [N/(rad/s)**2]
};

}
;
//namespace Onboard
