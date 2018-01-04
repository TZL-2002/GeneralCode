/* A file containing some constants, which ideally we later do more nicely.
 *
 * These are used by the controller, in the logic.
 *
 * Effectively, centralized hard-coding.
 */

#include "Common/Math/OnboardMatrix.hpp"

namespace Onboard {

class QuadcopterConstants {
 public:

  enum QuadcopterType {
    QC_TYPE_INVALID = 0,
    QC_TYPE_CF_STANDARD = 1,
    QC_TYPE_CF_BIGMOTORSPROPS = 2,
    QC_TYPE_CF_LARGEQUAD = 3,
    QC_TYPE_CF_FEEDTHROUGH,
    QC_TYPE_COUNT,  //number of different types
  };

  QuadcopterConstants(QuadcopterType t) {

    //default control parameters:
    posControl_natFreq = 2.0f;
    posControl_damping = 0.7f;
    angVelControl_timeConst_xy = 0.03f;
    attControl_timeConst_xy = 0.20f;
    angVelControl_timeConst_z = 0.5f;
    attControl_timeConst_z = 1.0f;

    float const perCellLowVoltage = 3.0f;  //[V]
    lowBatteryThreshold  = 0.0f;//invalid

    switch (t) {
      case QC_TYPE_CF_STANDARD:
        mass = 38e-3;
        inertia_xx = 16e-6f;
        inertia_zz = 29e-6f;
        armLength = 46e-3f;

        propellerThrustFromSpeedSqr = float(3.58e-8f);  //[N/(rad/s)**2] Standard CF motors and props
        propellerTorqueFromThrust = 0.0006;  //[N.m/N]
        prop0SpinDir = 1;  //prop zero spins upwards

        maxThrustValue = 1.5f * 9.81f * mass;  //todo (?)

        angVelControl_timeConst_xy = 0.04f;
        attControl_timeConst_xy = 0.40f;

        lowBatteryThreshold = 1*perCellLowVoltage; //1 cell lipo

        valid = true;
        break;
      case QC_TYPE_CF_BIGMOTORSPROPS:
        mass = 39e-3;
        inertia_xx = 30e-6f;
        inertia_zz = 60e-6f;
        armLength = 48e-3f;

        propellerThrustFromSpeedSqr = float(4.14e-8f);  //[N/(rad/s)**2]  //Standard CF motors and props
        propellerTorqueFromThrust = 0.001;  //??? [N.m/N]
        prop0SpinDir = 1;  //prop zero spins upwards

        maxThrustValue = 1.5f * 9.81f * mass;  //todo (?)

        lowBatteryThreshold = 1*perCellLowVoltage; //1 cell lipo

        valid = true;
        break;
      case QC_TYPE_CF_LARGEQUAD:
        //TODO: Update with actual parameters
        mass = 0.6;
        inertia_xx = 3.02e-3f;
        inertia_zz = 5.84e-3f;
        armLength = 0.17f;

        propellerThrustFromSpeedSqr = float(6.41e-6f);  //[N/(rad/s)**2]  //Standard CF motors and props
        propellerTorqueFromThrust = 0.01716;  //??? [N.m/N]
        prop0SpinDir = 1;  //prop zero spins upwards

        maxThrustValue = 3.8f*4;  //todo (?)

        lowBatteryThreshold = 1*perCellLowVoltage; //1 cell lipo

        gyroInertia = 0.00064; //TODO: Check this value

        gyroCorrFactor = 1.0f;
        angVelControl_timeConst_xy = 0.0377f;
        attControl_timeConst_xy = 0.0755f;

        valid = true;
        break;
      case QC_TYPE_CF_FEEDTHROUGH:
        // Use arbitrary constants since the vehicle will not be allowed to fly using this type
        valid = false;
        mass = 1;
        inertia_xx = 1;
        inertia_zz = 1;
        armLength = 1;
        propellerThrustFromSpeedSqr = 0;
        propellerTorqueFromThrust = 0;
        maxThrustValue = 0;
        prop0SpinDir = 0;

        lowBatteryThreshold = 1*perCellLowVoltage; //1 cell lipo (?)
        return;
      default:
        valid = false;
        mass = 1;
        inertia_xx = 1;
        inertia_zz = 1;
        armLength = 1;
        propellerThrustFromSpeedSqr = 0;
        propellerTorqueFromThrust = 0;
        maxThrustValue = 0;
        prop0SpinDir = 0;

        break;
    }

    inertiaMatrix(0,0) = inertia_xx;
    inertiaMatrix(1,1) = inertia_xx;
    inertiaMatrix(2,2) = inertia_zz;

    return;
  }

  static char const* GetNameString(QuadcopterType t) {
    switch (t) {
      case QC_TYPE_CF_STANDARD:
        return "QC_TYPE_CF_STANDARD";
      case QC_TYPE_CF_BIGMOTORSPROPS:
        return "QC_TYPE_CF_BIGMOTORSPROPS";
      case QC_TYPE_CF_LARGEQUAD:
        return "QC_TYPE_CF_LARGEQUAD";
      case QC_TYPE_CF_FEEDTHROUGH:
        return "QC_TYPE_CF_FEEDTHROUGH";
      default:
        return "INVALID_TYPE!";
    }
  }

  float mass, inertia_xx, inertia_zz, armLength;
  float propellerThrustFromSpeedSqr, propellerTorqueFromThrust, maxThrustValue;
  float gyroInertia, gyroCorrFactor;
  int prop0SpinDir;

  //controller parameters:
  float posControl_natFreq;
  float posControl_damping;
  float angVelControl_timeConst_xy;
  float attControl_timeConst_xy;
  float angVelControl_timeConst_z;
  float attControl_timeConst_z;

  float lowBatteryThreshold;

  bool valid;

  Matrix<3, 3> inertiaMatrix = Onboard::ZeroMatrix<3,3>();

};

}
//namespace Onboard
