/* A controller for quadcopters.
 */

#pragma once
#include "Common/Math/Vec3.hpp"
#include "Common/Math/Rotation.hpp"

#include "Components/Logic/QuadcopterPositionController.hpp"
#include "Components/Logic/QuadcopterAttitudeController.hpp"

namespace Offboard {

//The controller that tracks velocity & position, outputs desired acceleration vector.
class QuadcopterPositionControllerWIntegral {
 public:
  QuadcopterPositionControllerWIntegral()
      : _natFreq(0),
        _dampingRatio(0),
        _integralGain(0) {
    //nothing here
    _integratedPositionError = Vec3f(0,0,0);
  }

  void SetParameters(float natFreq, float dampingRatio, float integralConst) {
    _natFreq = natFreq;
    _dampingRatio = dampingRatio;
    _integralGain = integralConst;
  }

  //full position feedback, optional feed-forwards
  inline Vec3f GetDesAcceleration(float dt, Vec3f estPos, Vec3f estVel,
                                  Vec3f desPos, Vec3f desVel = Vec3f(0, 0, 0),
                                  Vec3f desAcc = Vec3f(0, 0, 0)) {
    _integratedPositionError += (desPos - estPos) * dt;
    return (desPos - estPos) * _natFreq * _natFreq
        + (desVel - estVel) * 2 * _natFreq * _dampingRatio + desAcc
        + _integralGain * _integratedPositionError;
  }
  /*
   //Only velocity control
   inline Vec3f GetDesAccelerationVelCtrl(Vec3f estVel, Vec3f desVel = Vec3f(0,0,0), Vec3f desAcc = Vec3f(0,0,0)) const
   {
   return GetDesAcceleration(Vec3f(0,0,0), estVel, Vec3f(0,0,0), desVel, desAcc);
   }
   */

 private:
  float _natFreq;  //closed-loop natural frequency [rad/s]
  float _dampingRatio;  //closed-loop damping ratio [1]
  float _integralGain;
  Vec3f _integratedPositionError;
};

/**! A high-level controller for a quadcopter. Is mostly a wrapper for the onboard code.
 *
 * The controller is *static*, that is it has no memory (integrators, etc.)
 */
class QuadcopterController {

 public:
  QuadcopterController();

  /**! Run full feedback controller.
   * Can set the desired velocity, attitude and angular velocity to zero if feedforwards aren't available.
   */
  void Run(float dt, Vec3d const curPos, Vec3d const curVel,
           Rotationd const curAtt, Vec3d const desPos, Vec3d const desVel,
           Vec3d const desAcc, Vec3d &outCmdAngVel, double &outCmdThrust) ;

//  /**! Run only velocity feedback
//   * Can set the desired attitude and angular velocity to zero if feedforwards aren't available.
//   */
//  void RunVel(Vec3d const curVel, Rotationd const curAtt, Vec3d const desVel,
//              Rotationd const desAtt, Vec3d const desAngVel,
//              Vec3d &outCmdAngVel, double &outCmdThrust) const {
//    Run(Vec3d(0, 0, 0), curVel, curAtt, Vec3d(0, 0, 0), desVel, desAtt,
//        desAngVel, outCmdAngVel, outCmdThrust);
//  }
//
//  /**! Run only attitude feedback
//   * Can set the desired attitude and angular velocity to zero if feedforwards aren't available.
//   */
//  void RunAtt(Rotationd const curAtt, Rotationd const desAtt,
//              Vec3d const desAngVel, Vec3d &outCmdAngVel,
//              double &outCmdThrust) const {
//    Run(Vec3d(0, 0, 0), Vec3d(0, 0, 0), curAtt, Vec3d(0, 0, 0), Vec3d(0, 0, 0),
//        desAtt, desAngVel, outCmdAngVel, outCmdThrust);
//  }

 private:
  QuadcopterPositionControllerWIntegral _posCtrl;
  Onboard::QuadcopterAttitudeController _attCtr;
};

}
