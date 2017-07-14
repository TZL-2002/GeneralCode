#pragma once

#include "Common/Math/Vec3.hpp"

namespace Onboard {

//The controller that tracks angular velocities, and outputs desired torques
class QuadcopterAngularVelocityController {
 public:
  QuadcopterAngularVelocityController()
      : _timeConst_xy(0),
        _timeConst_z(0),
        _inertia_xx(0),
        _inertia_zz(0) {
    //nothing here
  }

  void SetParameters(float timeConst_xy, float timeConst_z, float inertia_xx,
                     float inertia_zz) {
    _timeConst_xy = timeConst_xy;
    _timeConst_z = timeConst_z;
    _inertia_xx = inertia_xx;
    _inertia_zz = inertia_zz;
  }

  Vec3f GetDesiredTorques(const Vec3f desiredAngVel, const Vec3f estAngVel) {
    //TODO: we should include a feed-forward correction for the nonlinearity,
    // i.e. omega.cross(inertia*omega)
    Vec3f desTorque;
    desTorque.x = (desiredAngVel.x - estAngVel.x)
        * (_inertia_xx / _timeConst_xy);
    desTorque.y = (desiredAngVel.y - estAngVel.y)
        * (_inertia_xx / _timeConst_xy);
    desTorque.z = (desiredAngVel.z - estAngVel.z)
        * (_inertia_zz / _timeConst_z);
    return desTorque;
  }

 private:

  float _timeConst_xy;  //time constant for roll & pitch rate [s]
  float _timeConst_z;	 //time constant for yaw rate [s]

  float _inertia_xx, _inertia_zz;  //assume xx = yy, no off-diagonals. todo: implement the full matrix

};

}

//namespace Onboard
