#include "MocapStateEstimator.hpp"

using namespace Offboard;

unsigned const MAX_NUM_CONSECUTIVE_REJECTION = 20;  //TODO: make this a parameter

MocapStateEstimator::MocapStateEstimator(BaseTimer* const masterTimer,
                                         unsigned const id)
    : _id(id),
      _estimateTimer(masterTimer),
      _lastGoodMeasUpdate(masterTimer),
      _initialized(false) {
  _numMeasRejected = 0;

  _measRejectDist = 3.0;

  _timeConstantTrackAngVel = 0.03;  //TODO!

  //rough guesses!
  _measNoiseStdDevPos = 0.01;//[m]
  _measNoiseStdDevAtt = 5*M_PI/180; //[rad]
  _procNoiseStdDevPos = 0.25*9.81; // [m/s**2]
  _procNoiseStdDevAtt = 100; // [rad/s**2]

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

  _variancePosition(0, 0) = 1.0;  //Magic numbers, but should get drowned out quickly by measurements
  _variancePosition(1, 1) = 1.0;  //Magic numbers, but should get drowned out quickly by measurements
  _variancePosition(0, 1) = _variancePosition(1, 0) = 0.0;

  _varianceAttitude(0, 0) = 0.2;  //Magic numbers, but should get drowned out quickly by measurements
  _varianceAttitude(1, 1) = 1.0;  //Magic numbers, but should get drowned out quickly by measurements
  _varianceAttitude(0, 1) = _varianceAttitude(1, 0) = 0.0;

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

    //update the variance
    Eigen::Matrix<double, 2, 2> Apos, Qpos;
    Apos << 1, dtPredict, 0, 1;
    Qpos << 0, 0, 0, dtPredict * dtPredict * _procNoiseStdDevPos;
    Eigen::Matrix<double, 2, 2> Aatt, Qatt;
    Aatt << 1, dtPredict, 0, exp(-dtPredict/_timeConstantTrackAngVel);
    Qatt << 0, 0, 0, dtPredict * dtPredict * _procNoiseStdDevAtt;

    auto newPosVar = Apos * _variancePosition * Apos.transpose() + Qpos;
    auto newAttVar = Aatt * _varianceAttitude * Aatt.transpose() + Qatt;

    _variancePosition = newPosVar;
    _varianceAttitude = newAttVar;
  }

  //decide whether to reject the measurements:

  double const innovationCovPos = _variancePosition(0, 0)
      + _measNoiseStdDevPos * _measNoiseStdDevPos;  //scalar measurement, so easy
  double const innovationCovAtt = _varianceAttitude(0, 0)
      + _measNoiseStdDevAtt * _measNoiseStdDevAtt;  //scalar measurement, so easy

  double distMeasPos = (measPos - _pos).GetNorm2() / sqrt(innovationCovPos);
  double distMeasAtt = (measAtt.Inverse() * _att).GetAngle()
      / sqrt(innovationCovAtt);

  bool shouldRejectMeas = false;
  if ((distMeasPos > _measRejectDist) or (distMeasAtt > _measRejectDist)) {
    shouldRejectMeas = true;
  }

  if (shouldRejectMeas
      && _numMeasRejectedConsecutively < MAX_NUM_CONSECUTIVE_REJECTION) {
    _numMeasRejected++;
    _numMeasRejectedConsecutively++;
  } else {
    _numMeasRejectedConsecutively = 0;
    _lastGoodMeasUpdate.Reset();
    //Compute KF gain:
    Eigen::Matrix<double, 1, 2> H;
    H << 1, 0;
    auto gainPos = _variancePosition * H.transpose() * (1 / innovationCovPos);
    auto gainAtt = _varianceAttitude * H.transpose() * (1 / innovationCovAtt);

    //update position
    Vec3d measErrPos = measPos - _pos;
    _pos += gainPos(0, 0) * measErrPos;
    _vel += gainPos(1, 0) * measErrPos;

    //update attitude (is slightly more delicat)
    Vec3d measErrAtt = (measAtt * _att.Inverse()).ToRotationVector();
    _att = Rotationd::FromRotationVector(gainAtt(0, 0) * measErrAtt) * _att;
    _angVel += gainAtt(1, 0) * measErrAtt;

    auto newPosVar = (Eigen::Matrix<double, 2, 2>::Identity() - gainPos * H)
        * _variancePosition;
    auto newAttVar = (Eigen::Matrix<double, 2, 2>::Identity() - gainAtt * H)
        * _varianceAttitude;

    _variancePosition = newPosVar;
    _varianceAttitude = newAttVar;
  }

  //ensure symmetry:
  auto newPosVar = (_variancePosition + _variancePosition.transpose()) * 0.5;
  auto newAttVar = (_varianceAttitude + _varianceAttitude.transpose()) * 0.5;

  _variancePosition = newPosVar;
  _varianceAttitude = newAttVar;
}

