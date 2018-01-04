#pragma once

#include "Common/Math/Rotation.hpp"
#include "Common/Math/Vec3.hpp"
#include "Common/Math/OnboardMatrix.hpp"

namespace Onboard {

//The controller that tracks attitude, and outputs desired torques
//This differs from the quadcopter attitude controller which outputs angular velocities
class GyrocopterAttitudeController {
 public:
  GyrocopterAttitudeController()
      : _gainOnAng(0),
        _gainOffAng(0),
        _gainOnAngVel(0),
        _gainYaw(0),
        _gainYawRate(0) {
    //nothing here
  }
  void SetParameters(float gainOnAng, float gainOffAng, float gainOnAngVel,
                     float gainYaw, float gainYawRate) {
    _gainOnAng = gainOnAng;
    _gainOffAng = gainOffAng;
    _gainOnAngVel = gainOnAngVel;
    _gainYaw = gainYaw;
    _gainYawRate = gainYawRate;
  }

  Vec3f GetDesiredTorques(const Rotationf desAttitude,
                                  const Rotationf estAttitude,
                                  const Vec3f estAngVel) const {
//    const Vec3f desRotVec = (estAttitude.Inverse() * desAttitude)
//        .ToRotationVector();
//    Vec3f desAngVel;
//    desAngVel.x = desRotVec.x / _timeConst_xy;
//    desAngVel.y = desRotVec.y / _timeConst_xy;
//    desAngVel.z = desRotVec.z / _timeConst_z;
//
//    Vec3f angVelError = desiredAngVel - estAngVel;
//    Vec3f desAngAccel(angVelError.x/_timeConst_xy,
//                      angVelError.y/_timeConst_xy,
//                      angVelError.z/_timeConst_z);
//
//    Vec3f nonlinCorrection = estAngVel.Cross(_inertiaMatrix*estAngVel);
//
//    Vec3f gyroAngMomentum(0, 0, _gyroInertia*gyroSpeed);
//    Vec3f gyroCorrection = estAngVel.Cross(gyroAngMomentum)*_gyroCorrFactor;
//
//    Vec3f desTorque = _inertiaMatrix*desAngAccel + nonlinCorrection + gyroCorrection;




    const Vec3f desRotVec = (estAttitude.Inverse() * desAttitude)
        .ToRotationVector();
    Vec3f desTorque(0,0,0);
    desTorque.x = _gainOnAng*desRotVec.x + _gainOffAng*desRotVec.y - _gainOnAngVel*(estAngVel.x);
    desTorque.y = _gainOnAng*desRotVec.y - _gainOffAng*desRotVec.x - _gainOnAngVel*(estAngVel.y);
    desTorque.z = _gainYaw*desRotVec.z - _gainYawRate*estAngVel.z;

    return desTorque;
  }

 private:

  //TODO: Come up with names that make more sense
  float _gainOnAng;  // Gain for attitude error about axis to be controlled
  float _gainOffAng;  // Gain for attitude error about axis perpendicular to the axis to be controlled
  float _gainOnAngVel; // Gain for angular velocity error about axis to be controlled
  float _gainYaw;  // Gain for yaw error
  float _gainYawRate; // Gain for yaw rate error

};

}
//namespace Onboard
