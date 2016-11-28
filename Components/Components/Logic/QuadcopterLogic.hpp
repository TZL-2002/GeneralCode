#pragma once

#include "Common/Time/Timer.hpp"

#include "Components/Logic/QuadcopterPositionController.hpp"
#include "Components/Logic/QuadcopterAttitudeController.hpp"
#include "Components/Logic/QuadcopterAngularVelocityController.hpp"
#include "Components/Logic/QuadcopterMixer.hpp"
#include "Components/Logic/KalmanFilter6DOF.hpp"

namespace Onboard {
class QuadcopterLogic {
 public:
  QuadcopterLogic(BaseTimer* const timer);

  void Initialise();

  void Run();

  void SetBatteryMeasurement(float voltage, float current) {
    _battMeas.isNew = true;
    _battMeas.count++;
    _battMeas.voltage = voltage;
    _battMeas.current = current;
  }

  void SetIMUMeasurementRateGyro(float x, float y, float z) {
    _imuRateGyro.isNew = true;
    _imuRateGyro.count++;
    _imuRateGyro.meas = Vec3f(x, y, z);
  }

  void SetIMUMeasurementAccelerometer(float x, float y, float z) {
    _imuAccelerometer.isNew = true;
    _imuAccelerometer.count++;
    _imuAccelerometer.meas = Vec3f(x, y, z);
  }

  void SetUWBMeasurement(float const range,
                         uint8_t const responderId){
    //TODO, nicer logic here
    _uwbRangeMeas.isNew = true;
    _uwbRangeMeas.targetId = responderId;
    _uwbRangeMeas.range = range;
  }

  enum FlightState {
    //TODO: add an initial state to enable...
    FS_FULLY_AUTONOMOUS,
    FS_PANIC,  //sink, motors always remain off
  };

  void GetEstimate(Vec3f &pos, Vec3f &vel, Rotationf &att, Vec3f &angVel) const {
    pos =  _kf.GetPosition();
    vel =  _kf.GetVelocity();
    att =  _kf.GetAttitude();
    angVel =  _kf.GetAngularVelocity();
  }

  float GetMotorSpeedCmd(unsigned i) const {
    assert(i < 4);
    return _desMotorSpeeds[i];
  }

  uint8_t GetNextUWBRangingTarget(void) const{
    if(!_numRangingTargets){
      return 0;
    }
    return _rangingTargetIds[_nextRangingTargetIdx];

  }

  void PrintStatus() const  //for debugging purposes
  {
    printf("Quad logic debugging status, over %d cycles\n", _cycleCounter);
    printf("\tBattery:\n");
    printf("\t\tnum meas = %d, last = [%.3fV, %.3fA]\n", _battMeas.count,
           double(_battMeas.voltage), double(_battMeas.current));
    printf("\tAccelerometer:\n");
    printf("\t\tnum meas = %d, last = (%.3f, %.3f, %.3f)m/s**2\n",
           _imuAccelerometer.count, double(_imuAccelerometer.meas.x),
           double(_imuAccelerometer.meas.y), double(_imuAccelerometer.meas.z));
    printf("\tRate gyro:\n");
    printf("\t\tnum meas = %d, last = (%.3f, %.3f, %.3f)m/s**2\n",
           _imuRateGyro.count, double(_imuRateGyro.meas.x),
           double(_imuRateGyro.meas.y), double(_imuRateGyro.meas.z));
    printf("\tUWB ranges:\n");
    printf("\t\tnum meas = %d, last id = %d, range = %.3fm\n",
           _uwbRangeMeas.count, _uwbRangeMeas.targetId, double(_uwbRangeMeas.range));
    printf("\n\n\n");
  }

  int AddRangingTargetId(uint8_t targetId, Vec3f targetPosition){
    if(_numRangingTargets >= MAX_NUM_RANGING_TARGETS){
      return -1;
    }
    _rangingTargetIds[_numRangingTargets] = targetId;
    _rangingTargetPositions[_numRangingTargets] = targetPosition;
    _numRangingTargets++;
    return 0;
  }

  void SetDesiredPosition(Vec3f pos){
    _desPos = pos;
  }

 private:

  int GetRangingTargetPosition(const uint8_t id, Vec3f &posOut);

  FlightState _state;

  Timer _timer;

  unsigned _cycleCounter;//how many times has Run() been called?

  //controllers
  QuadcopterPositionController _posCtrl;
  QuadcopterAttitudeController _attCtr;
  QuadcopterAngularVelocityController _angVelCtrl;
  QuadcopterMixer _mixer;

  //state estimator
  KalmanFilter6DOF _kf;

  //desired position:
  Vec3f _desPos;

  float _desMotorSpeeds[4];
  float _mass;  //[kg]

  struct {
    bool isNew;
    unsigned count;
    float voltage;
    float current;
  } _battMeas;

  struct Vec3fMeas {
    bool isNew;
    unsigned count;
    Vec3f meas;
  };

  Vec3fMeas _imuRateGyro, _imuAccelerometer;  //imu measurements

  struct {
    bool isNew;
    unsigned count;
    uint8_t targetId;
    float range;
  } _uwbRangeMeas;

  enum {
    MAX_NUM_RANGING_TARGETS = 32,
  };
  uint8_t _rangingTargetIds[MAX_NUM_RANGING_TARGETS];
  Vec3f _rangingTargetPositions[MAX_NUM_RANGING_TARGETS];//TODO: This should become part of what the radios communicate, rather than stored by each individually
  unsigned _numRangingTargets;
  uint8_t _nextRangingTargetIdx;
};

}  // namespace Onboard
