#pragma once

namespace Onboard {

//Computes the forces necessary to achieve a given total force & torques.
// Note: The motors are assumed to NOT lie on the axes, and specifically
//  motor 1 is at (x,y) = l*(+sqrt(2), -sqrt(2))
//  motor 2 is at (x,y) = l*(-sqrt(2), -sqrt(2))
//  motor 3 is at (x,y) = l*(-sqrt(2), +sqrt(2))
//  motor 4 is at (x,y) = l*(+sqrt(2), +sqrt(2))
class QuadcopterMixer {
 public:
  //prop0SpinDir is +1 if the prop FR spins upwards
  QuadcopterMixer()
      : _d(0),
        _kt(0),
        _kf(0) {
    //nothing here
  }

  void SetParameters(float armLength, float propellerThrustFromSpeedSqr,
                     float propellerTorqueFromThrust, int prop0SpinDir) {
    _d = armLength / sqrtf(2.0f);
    _kt = prop0SpinDir * propellerTorqueFromThrust;
    _kf = propellerThrustFromSpeedSqr;
  }

  void GetMotorForces(const float totF, const Vec3f t, float f[4]) {

    f[0] = (-t.x / _d - t.y / _d - t.z / _kt + totF) / 4.0f;
    f[1] = (-t.x / _d + t.y / _d + t.z / _kt + totF) / 4.0f;
    f[2] = (+t.x / _d + t.y / _d - t.z / _kt + totF) / 4.0f;
    f[3] = (+t.x / _d - t.y / _d + t.z / _kt + totF) / 4.0f;

    //todo: smart saturation?
    return;
  }

  float PropellerSpeedFromThrust(float thrust) const {
    if(thrust <= 0){
      return 0;
    }
    return sqrtf(thrust / _kf);
  }

 private:
  float _d;  //distance from COM to propeller centre, in each component (=armlength/sqrt(2))
  float _kt;  //prop torque constant, [N.m/N]
  float _kf;  //prop force constant, [N/(rad/s)**2]
};

}

//namespace Onboard
