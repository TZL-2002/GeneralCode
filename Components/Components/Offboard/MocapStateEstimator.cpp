#include "MocapStateEstimator.hpp"

using namespace Offboard;

unsigned const MAX_NUM_CONSECUTIVE_REJECTION = 3;  //TODO: make this a parameter

MocapStateEstimator::MocapStateEstimator(BaseTimer* const masterTimer,
                                         unsigned const id)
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
  _posGainPos = 0.0951531591751;
  _posGainVel = 0.951234377441;

  _timeConstantTrackAngVel = 0.03;  //TODO!

  Reset();
}

void MocapStateEstimator::Reset() {
  _initialized = false;
  _pos = Vec3d(0, 0, 0);
  _vel = Vec3d(0, 0, 0);
  _att = Rotationd::Identity();
  _lastMeasAtt = Rotationd::Identity();
  _angVel = Vec3d(0, 0, 0);

  _predictedAcceleration = Vec3d(0, 0, 0);
  _predictedAngularVelocity = Vec3d(0, 0, 0);

  //estimate is valid *now*:
  _estimateTimer.Reset();
  _lastGoodMeasUpdate.Reset();

}

MocapStateEstimator::MocapEstimatedState MocapStateEstimator::GetPrediction(
    double const dt) const {

  double dtPredict = dt + _estimateTimer.GetSeconds<double>();

  MocapEstimatedState est;

  est.pos = _pos + _vel * dtPredict
      + _predictedAcceleration * dtPredict * dtPredict / 2;
  est.vel = _vel + _predictedAcceleration * dtPredict;
  est.att = _att * Rotationd::FromRotationVector(_angVel * dtPredict);

  double const mixConstAngVelPredict = exp(-dt / _timeConstantTrackAngVel);
  est.angVel = mixConstAngVelPredict * _angVel
      + (1 - mixConstAngVelPredict) * _predictedAngularVelocity;

  return est;
}

void MocapStateEstimator::UpdateWithMeasurement(Vec3d const measPos,
                                                Rotationd const measAtt) {
  std::lock_guard<std::mutex> guard(_mutexEstimate);
  if (!_initialized) {
    _initialized = true;
    _pos = measPos;
    _vel = Vec3d(0, 0, 0);
    _att = measAtt;
    _lastMeasAtt = measAtt;
    _angVel = Vec3d(0, 0, 0);

    _lastGoodMeasUpdate.Reset();
    return;
  }

  double const dtPredict = _estimateTimer.GetSeconds<double>();
  if (dtPredict > 0) {
    Vec3d const pos(_pos);
    Vec3d const vel(_vel);
    Rotationd const att(_att);
    Vec3d const angVel(_angVel);

    //TODO should be stored, somehow.
    _pos = pos + vel * dtPredict;
    _vel = vel + _predictedAcceleration * dtPredict;
    _att = att * Rotationd::FromRotationVector(angVel * dtPredict);
    double const mixConstAngVelPredict = exp(
        -dtPredict / _timeConstantTrackAngVel);
    _angVel = mixConstAngVelPredict * angVel
        + (1 - mixConstAngVelPredict) * _predictedAngularVelocity;
    _estimateTimer.Reset();
  }

  //decide whether to reject the measurements:
  double const distMeasPos = (measPos - _pos).GetNorm2();
  double const distMeasAtt = (measAtt.Inverse() * _att).GetAngle();

  bool shouldRejectMeas = false;
  if ((distMeasPos > _measRejectDistTranslation)
      or (distMeasAtt > _measRejectDistRotation)) {
    shouldRejectMeas = true;
  }

  if (shouldRejectMeas
      && _numMeasRejectedConsecutively < MAX_NUM_CONSECUTIVE_REJECTION) {
    _numMeasRejected++;
    _numMeasRejectedConsecutively++;
  } else {
    _numMeasRejectedConsecutively = 0;
    /////////Run the attitude estimate:
    double const dtMeas = _lastGoodMeasUpdate.GetSeconds<double>();

    //compute discrete-time time constant:
    double const c = exp(-dtMeas / _lowPassFiltTimeConstEquivAttitude);
    /* attitude low-pass: note,
     *   - if c=0, we get I*_att = _att
     *   - if c=1, we get  measAtt*_att.Inverse()*_att = measAtt
     * Everything in between is an interpolation.
     */
    _att = Rotationd::FromRotationVector(
        c * (measAtt * _att.Inverse()).ToRotationVector()) * _att;

    Vec3d const measAngVel = -(_att.Inverse() * _lastMeasAtt).ToRotationVector()
        / dtMeas;
    _angVel = c * _angVel + (1 - c) * measAngVel;

    _lastMeasAtt = _att;

    /////////Run the position estimate:
    Vec3d measErr = measPos - _pos;
    _pos += _posGainPos * measErr;
    _vel += _posGainVel * measErr;

    //good measurement, use it:
    _lastGoodMeasUpdate.Reset();
  }

}

