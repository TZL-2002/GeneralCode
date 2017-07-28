#pragma once

#include "Common/Math/Rotation.hpp"
#include "Common/Math/Vec3.hpp"

namespace Onboard {

//The controller that tracks attitude, and outputs desired angular velocity
class QuadcopterAttitudeController {
 public:
  QuadcopterAttitudeController()
      : _timeConst_xy(0),
        _timeConst_z(0) {
    //nothing here
  }
  void SetParameters(float timeConst_xy, float timeConst_z) {
    _timeConst_xy = timeConst_xy;
    _timeConst_z = timeConst_z;
  }

  float GetTimeConst_xy() const {
    return _timeConst_xy;
  }

  float GetTimeConst_z() const {
    return _timeConst_z;
  }

  Vec3f GetDesiredAngularVelocity(const Rotationf desAttitude,
                                  const Rotationf estAttitude) const {
    const Vec3f desRotVec = (estAttitude.Inverse() * desAttitude)
        .ToRotationVector();
    Vec3f desAngVel;
    desAngVel.x = desRotVec.x / _timeConst_xy;
    desAngVel.y = desRotVec.y / _timeConst_xy;
    desAngVel.z = desRotVec.z / _timeConst_z;

    return desAngVel;
  }

 private:

  float _timeConst_xy;  //time constant for roll & pitch rate [s]
  float _timeConst_z;	 //time constant for yaw rate [s]

};

}
//namespace Onboard
