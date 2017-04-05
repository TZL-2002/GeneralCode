/* An estimator that uses measurements from the motion capture system, and generates
 * an estimate of the vehicle's position, velocity, orientation, and angular velocity.
 */

#pragma once

#include <mutex>

#include "Common/Math/Vec3.hpp"
#include "Common/Math/Rotation.hpp"
#include "Common/Time/Timer.hpp"

//TODO FIXME: this needs to be thread-safe, mutex

namespace Offboard {

/**! A state estimator that tracks a 6DOF object, using mocap measurements
 * No assumptions on the dynamics are made. (which implies that there will be
 *   a time delay)
 *
 * The 6DOF are three in position, three in orientation.
 */
class MocapStateEstimator {
 public:
  MocapStateEstimator(BaseTimer* const masterTimer, unsigned const id);

  unsigned GetID()const{
    return _id;
  }

  Vec3d GetPosition() const {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    return _pos;
  }

  Vec3d GetVelocity() const {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    return _vel;
  }

  Rotationd GetAttitude() const {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    return _att;
  }

  Vec3d GetAngularVelocity() const {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    return _angVel;
  }

  unsigned GetMeasurementRejectionCount() const{
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    return _numMeasRejected;
  }

  void SetPosition(Vec3d in) {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    _pos = in;
  }

  void SetVelocity(Vec3d in) {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    _vel = in;
  }

  void SetAttitude(Rotationd in) {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    _att = in;
  }

  void SetAngularVelocity(Vec3d in) {
    std::lock_guard<std::mutex> guard(_mutexEstimate);
    _angVel = in;
  }

  void Predict(Vec3d const predAcc, Vec3d const predAngVel);//filter prediction step.
  void UpdateWithMeasurement(Vec3d const position,
                             Rotationd const attitude);

  uint64_t GetTimeSinceLastGoodMeasurement_us() const {
    return _lastGoodMeasUpdate.GetMicroSeconds();
  }

  bool GetIsInitialized() const {
    return _initialized;
  }

  void Reset();//Hard reset of all internal states

 private:
  unsigned _id;
  Timer _estimateTimer;  //when our estimate is valid (used for computing time delta)
  Timer _lastGoodMeasUpdate;

  bool _initialized;

  //our current state estimate:
  Vec3d _pos, _vel, _angVel;
  Rotationd _att;  //<vector in world frame> = _att*<vector in body frame>

  unsigned _numMeasRejected;

  //Constants:
  double _lowPassFiltTimeConstEquivAttitude; //Equivalent cts-time first-order filter time constant for attitude [s]
  double _posGainPos, _posGainVel; //gain values on the position
  double _measRejectDistTranslation, _measRejectDistRotation;  //if the measurement is too far from where we expect, we reject it.

  //Thread safety:
  std::mutex mutable _mutexEstimate;
};

}
