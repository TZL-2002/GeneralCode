/* A controller for quadcopters.
 */

#pragma once
#include "Common/Math/Vec3.hpp"
#include "Common/Math/Rotation.hpp"

#include "Components/Logic/QuadcopterPositionController.hpp"
#include "Components/Logic/QuadcopterAttitudeController.hpp"

namespace Offboard {

/**! A high-level controller for a quadcopter. Is mostly a wrapper for the onboard code.
 *
 * The controller is *static*, that is it has no memory (integrators, etc.)
 */
class QuadcopterController {

 public:
  QuadcopterController();

  void SetMinMaxAcceleration(const double minVerticalProperAcc,
                             const double maxProperAcc);

  void SetParameters(const double posControl_natFreq,
                     const double posControl_damping,
                     const double attControl_timeConst_xy,
                     const double attControl_timeConst_z);

  /**! Run full feedback controller.
   * Can set the desired velocity, attitude and angular velocity to zero if feedforwards aren't available.
   */
  void Run(Vec3d const curPos, Vec3d const curVel, Rotationd const curAtt,
           Vec3d const desPos, Vec3d const desVel, Vec3d const desAcc,
           double const desiredYawAngle, Vec3d &outCmdAngVel,
           double &outCmdThrust) const;

  double GetPositionControlNaturalFrequency() const {
    return double(_posCtrl.GetNaturalFrequency());
  }

  double GetPositionControlDamping() const {
    return double(_posCtrl.GetDamping());
  }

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

  Onboard::QuadcopterPositionController _posCtrl;
  Onboard::QuadcopterAttitudeController _attCtr;
 private:

  double _minVerticalProperAcceleration;  //related to the biggest angle that we allow to command [m/s**2]
  double _maxProperAcc;  //maximum proper acceleration we may command, [m/s**2]
};

}
