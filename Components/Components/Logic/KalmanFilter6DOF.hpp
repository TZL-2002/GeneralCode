#pragma once

#include "Common/Math/OnboardMatrix.hpp"
#include "Common/Math/Vec3.hpp"
#include "Common/Math/Rotation.hpp"

#include "Common/Time/Timer.hpp"

namespace Onboard {

class KalmanFilter6DOF {
  enum {
    I_POS = 0,
    I_VEL = 3,
    I_ATT = 6,
    NUM_STATES = 9,  //
  };

 public:
  KalmanFilter6DOF(BaseTimer* const masterTimer);

  Vec3f GetPosition() const {
    return _pos;
  }

  Vec3f GetVelocity() const {
    return _vel;
  }

  Rotationf GetAttitude() const {
    return _att;
  }

  Vec3f GetAngularVelocity() const {
    return _angVel;
  }

  unsigned GetMeasurementRejectionCount() const{
    return _numMeasRejected;
  }

  void SetPosition(Vec3f in) {
    _pos = in;
  }

  void SetVelocity(Vec3f in) {
    _vel = in;
  }

  void SetAttitude(Rotationf in) {
    _att = in;
  }

  void SetAngularVelocity(Vec3f in) {
    _angVel = in;
  }

  void Predict(Vec3f const gyro, Vec3f const acc);
  void UpdateWithRangeMeasurement(Vec3f const targetPosition,
                                  float const range);

  uint64_t GetTimeSinceLastGoodMeasurement_us() const {
    return _lastGoodMeasUpdate.GetMicroSeconds();
  }

  void Reset();

 private:
  void MakeCovarianceSymmetric();

  Timer _estimateTimer;  //when our estimate is valid.
  Timer _lastGoodMeasUpdate;

  bool _initialized;

  //our current state estimate:
  Vec3f _pos, _vel, _angVel;
  Rotationf _att;  //<vector in world frame> = _att*<vector in body frame>
  Vec3f _lastMeasUpdateAttCorrection;
  //covariance:
  Matrix<NUM_STATES, NUM_STATES> _cov;

  //Constants:

  float _initStdDevPos;  //[m]
  float _initStdDevVel;  //[m/s]
  float _initStdDevAtt_aboutGravity, _initStdDevAtt_perpToGravity;  //[rad]
  float _measNoiseStdDevRateGyro;  //[rad/s]
  float _measNoiseStdDevAccelerometer;  //[rad/s]
  float _measNoiseStdDevRangeMeasurements;  //[m]

  float _outlierDetectionStatisticalDist;//Mahalanobis distance to reject measurements [1]
  unsigned _numMeasRejected;

};

}  //namespace Onboard
