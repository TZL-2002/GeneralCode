/* A file containing some constants, which ideally we later do more nicely.
 *
 * These are used by the controller, in the logic.
 *
 * Effectively, centralized hard-coding.
 */

namespace Onboard {

class QuadcopterConstants {
 public:

  enum QuadcopterType {
    QC_TYPE_INVALID = 0,
    QC_TYPE_CF_STANDARD = 1,
    QC_TYPE_CF_BIGMOTORSPROPS = 2,
    QC_TYPE_COUNT,  //number of different types
  };

  QuadcopterConstants(QuadcopterType t) {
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

        valid = true;
        return;
      case QC_TYPE_CF_BIGMOTORSPROPS:
        mass = 39e-3;
        inertia_xx = 30e-6f;
        inertia_zz = 60e-6f;
        armLength = 48e-3f;

        propellerThrustFromSpeedSqr = float(4.14e-8f);  //[N/(rad/s)**2]  //Standard CF motors and props
        propellerTorqueFromThrust = 0.001;  //??? [N.m/N]
        prop0SpinDir = 1;  //prop zero spins upwards

        maxThrustValue = 1.5f * 9.81f * mass;  //todo (?)

        valid = true;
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
        return;
    }
  }

  static char const* GetNameString(QuadcopterType t) {
    switch (t) {
      case QC_TYPE_CF_STANDARD:
        return "QC_TYPE_CF_STANDARD";
      case QC_TYPE_CF_BIGMOTORSPROPS:
        return "QC_TYPE_CF_BIGMOTORSPROPS";
      default:
        return "INVALID_TYPE!";
    }
  }

  float mass, inertia_xx, inertia_zz, armLength;
  float propellerThrustFromSpeedSqr, propellerTorqueFromThrust, maxThrustValue;
  int prop0SpinDir;
  bool valid;

};

}
//namespace Onboard
