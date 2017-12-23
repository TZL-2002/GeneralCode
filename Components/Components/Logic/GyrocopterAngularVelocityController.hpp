#pragma once

#include "Common/Math/Vec3.hpp"
#include "Common/Math/OnboardMatrix.hpp"

namespace Onboard {

//The controller that tracks angular velocities, and outputs desired torques
class GyrocopterAngularVelocityController {
 public:
  GyrocopterAngularVelocityController()
      : _timeConst_xy(0),
        _timeConst_z(0),
        _gyroInertia(0),
        _gyroCorrFactor(0) {
    //Note: initializing time constants to 0 forces the user to call SetParameters before calling GetDesiredTorques
  }

  void SetParameters(float timeConst_xy, float timeConst_z,
                     Matrix<3, 3> inertiaMatrix,
                     float gyroInertia,
                     float gyroCorrFactor) {
    _timeConst_xy = timeConst_xy;
    _timeConst_z = timeConst_z;
    _inertiaMatrix = inertiaMatrix;
    _gyroInertia = gyroInertia;
    _gyroCorrFactor = gyroCorrFactor;
  }

  Vec3f GetDesiredTorques(const Vec3f desiredAngVel, const Vec3f estAngVel,
                          const float gyroSpeed) {

    Vec3f angVelError = desiredAngVel - estAngVel;
    Vec3f desAngAccel(angVelError.x/_timeConst_xy,
                      angVelError.y/_timeConst_xy,
                      angVelError.z/_timeConst_z);

    Vec3f nonlinCorrection = estAngVel.Cross(_inertiaMatrix*estAngVel);

    Vec3f gyroAngMomentum(0, 0, _gyroInertia*gyroSpeed);
    Vec3f gyroCorrection = estAngVel.Cross(gyroAngMomentum)*_gyroCorrFactor;

    Vec3f desTorque = _inertiaMatrix*desAngAccel + nonlinCorrection + gyroCorrection;

    return desTorque;
  }

 private:

  float _timeConst_xy;  //time constant for roll & pitch rate [s]
  float _timeConst_z;  //time constant for yaw rate [s]
  float _gyroInertia;  //momentum wheel inertia in kg*m^2

  // Tuning parameter for gyro feedforward term.
  // 0 -> Gyro angular momentum is not taken into account
  // 1 -> Include feedforward term to cancel gyrodynamic effects from momentum wheel
  // It's best to choose a value between 0 and 1 because if gyroCorrFactor is set to 1
  // the control inputs will likely saturate for large gyro angular momentum values.
  float _gyroCorrFactor;

  Matrix<3, 3> _inertiaMatrix;

};

}

//namespace Onboard
