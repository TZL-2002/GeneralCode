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
    _motorID[0] = 0;
    _motorID[1] = 1;
    _motorID[2] = 2;
    _motorID[3] = 3;
    _maxThrustPerPropeller = 1000000.0f;  //just a very large number

    for (int i = 0; i < 4; i++) {
      _corrFac[i] = 1.0f;
    }
  }

  void SetParameters(float armLength, float propellerThrustFromSpeedSqr,
                     float propellerTorqueFromThrust, int prop0SpinDir,
                     uint8_t motorID_FrRi, uint8_t motorID_ReRi,
                     uint8_t motorID_ReLe, uint8_t motorID_FrLe,
                     float maxThrustPerPropeller) {
    _d = armLength / sqrtf(2.0f);
    _kt = prop0SpinDir * propellerTorqueFromThrust;
    _kf = propellerThrustFromSpeedSqr;
    _maxThrustPerPropeller = maxThrustPerPropeller;

    _motorID[0] = motorID_FrRi;
    _motorID[1] = motorID_ReRi;
    _motorID[2] = motorID_ReLe;
    _motorID[3] = motorID_FrLe;

    //verify id map is OK
    for (int i = 0; i < 4; i++) {
      if (_motorID[i] >= 4) {
        _motorID[i] = 0;  //todo, would be nice to have a cleaner error message here.
      }
    }
  }

  void SetPropellerCorrectionFactors(float factors[4]) {
    for (int i = 0; i < 4; i++) {
      _corrFac[i] = factors[i];
    }
  }

  void GetMotorForces(const float totF, const Vec3f t, float outF[4]) {
    //outF is the output (similar to pass-bz-reference)

    //saturate the thrust, if needed
    float desF = totF > 4*_maxThrustPerPropeller ? 4*_maxThrustPerPropeller : totF;

    outF[_motorID[0]] = (-t.x / _d - t.y / _d - t.z / _kt + desF) / 4.0f;
    outF[_motorID[1]] = (-t.x / _d + t.y / _d + t.z / _kt + desF) / 4.0f;
    outF[_motorID[2]] = (+t.x / _d + t.y / _d - t.z / _kt + desF) / 4.0f;
    outF[_motorID[3]] = (+t.x / _d - t.y / _d + t.z / _kt + desF) / 4.0f;

    //todo: smart saturation?
    return;
  }

  void PropellerSpeedsFromThrust(float const thrusts[4],
                                 float outSpeeds[4]) const {
    for (int i = 0; i < 4; i++) {
      float const thrust = thrusts[i];
      if (thrust <= 0) {
        outSpeeds[i] = 0;
        continue;
      }
      outSpeeds[i] = sqrtf(thrust / (_corrFac[i] * _kf));
    }
    return;
  }

  // used for propeller calibration
  float GetUncorrectedForce(float const inSpeed) const {
    return _kf * inSpeed * inSpeed;
  }

 private:
  float _d;  //distance from COM to propeller centre, in each component (=armlength/sqrt(2))
  float _kt;  //prop torque constant, [N.m/N]
  float _kf;  //prop force constant, [N/(rad/s)**2]
  float _maxThrustPerPropeller;  // a saturation on the thrust we produce, to ensure we have something left for attitude control.
  float _corrFac[4];  //propeller correction factors, per motor.

  /*Forces are assumed to be assigned as follows:
   *       x
   *       ^
   *  f[3] |  f[0]
   *       |
   * y<----+-----
   *       |
   *  f[2] |  f[1]
   */
  uint8_t _motorID[4];  //motor assignment:
};

}

//namespace Onboard
