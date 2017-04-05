#include "MocapStateEstimator.hpp"

using namespace Offboard;

MocapStateEstimator::MocapStateEstimator(BaseTimer* const masterTimer, unsigned const id)
    : _id(id),
        _estimateTimer(masterTimer),
      _lastGoodMeasUpdate(masterTimer),
      _initialized(false) {
  _numMeasRejected = 0;

  //our rejection thresholds:
  _measRejectDistTranslation = 1.0;
  _measRejectDistRotation = 30 * (M_PI / 180.0);

  _lowPassFiltTimeConstEquivAttitude = 0.1;
  //from the script "CreateMocapPositionKF.py"
  _posGainPos = 0.181201093165 ;
  _posGainVel = 1.80975015606;
}

void MocapStateEstimator::Reset() {
  _initialized = false;
  _pos = Vec3d(0, 0, 0);
  _vel = Vec3d(0, 0, 0);
  _att = Rotationd::Identity();
  _angVel = Vec3d(0, 0, 0);

  //estimate is valid *now*:
  _estimateTimer.Reset();
  _lastGoodMeasUpdate.Reset();

}

void MocapStateEstimator::Predict(Vec3d const predAcc, Vec3d const predAngVel) {
  std::lock_guard<std::mutex> guard(_mutexEstimate);
  if (!_initialized) {
    //nothing to predict
    Reset();
    _estimateTimer.Reset();
    return;
  }

  //time since last run:
  float const dt = _estimateTimer.GetSeconds<float>();
  _estimateTimer.Reset();

  Vec3d const pos(_pos);
  Vec3d const vel(_vel);
  Rotationd const att(_att);
  Vec3d const angVel(_angVel);

  _pos = pos + vel * dt;
  _vel = vel + predAcc * dt;
  _att = att * Rotationd::FromRotationVector(angVel * dt);
  _angVel = predAngVel;//assume no change here, either
}

void MocapStateEstimator::UpdateWithMeasurement(Vec3d const measPos,
                                                Rotationd const measAtt) {
  std::lock_guard<std::mutex> guard(_mutexEstimate);
  if (!_initialized) {
    _initialized = true;
    _pos = measPos;
    _vel = Vec3d(0, 0, 0);
    _att = measAtt;
    _angVel = Vec3d(0, 0, 0);

    _lastGoodMeasUpdate.Reset();
    return;
  }

  double const dtMeas = _lastGoodMeasUpdate.GetSeconds<double>();

  //decide whether to reject the measurements:
  double const distMeasPos = (measPos - _pos).GetNorm2();
  double const distMeasAtt = (measAtt.Inverse() * _att).GetAngle();
  if ((distMeasPos > _measRejectDistTranslation)
      or (distMeasAtt > _measRejectDistRotation)) {
    _numMeasRejected++;
  } else {
    //good measurement, use it:
    _lastGoodMeasUpdate.Reset();
  }

  /////////Run the attitude estimate:

  //compute discrete-time time constant:
  double const c = exp(-dtMeas / _lowPassFiltTimeConstEquivAttitude);
  /* attitude low-pass: note,
   *   - if c=0, we get I*_att = _att
   *   - if c=1, we get  measAtt*_att.Inverse()*_att = measAtt
   * Everything in between is an interpolation.
   */
  _att = Rotationd::FromRotationVector(
      c * (measAtt * _att.Inverse()).ToRotationVector()) * _att;

  /////////Run the position estimate:
  Vec3d measErr = measPos - _pos;
  _pos += _posGainPos*measErr;
  _vel += _posGainVel*measErr;

}

