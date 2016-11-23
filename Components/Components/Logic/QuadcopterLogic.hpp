#pragma once

#include "Common/Time/Timer.hpp"

#include "Components/Logic/QuadcopterPositionController.hpp"
#include "Components/Logic/QuadcopterAttitudeController.hpp"
#include "Components/Logic/QuadcopterAngularVelocityController.hpp"
#include "Components/Logic/QuadcopterMixer.hpp"

namespace Onboard {
class QuadcopterLogic {
 public:
  QuadcopterLogic() {
    for (int i = 0; i < 4; i++) {
      _desMotorSpeeds[i] = 0;
    }
    _state = FS_FULLY_AUTONOMOUS;
    _mass = 0;

    _battMeas.isNew = false;
    _battMeas.count = 0;
    _battMeas.voltage = 0;
    _battMeas.current = 0;

    _imuRateGyro.isNew = false;
    _imuRateGyro.count = 0;
    _imuRateGyro.meas = Vec3f(0, 0, 0);
    _imuAccelerometer.isNew = false;
    _imuAccelerometer.count = 0;
    _imuAccelerometer.meas = Vec3f(0, 0, 0);
  }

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

  enum FlightState {
    //TODO: add an initial state to enable...
    FS_FULLY_AUTONOMOUS,
    FS_PANIC,  //sink, motors always remain off
  };

  void FakeEstimator(Vec3f estPos, Vec3f estVel, Rotationf estAtt,
                     Vec3f estAngVel) {

    _estPos = estPos;
    _estVel = estVel;
    _estAtt = estAtt;
    _estAngVel = estAngVel;
  }

  float GetMotorSpeedCmd(unsigned i) const {
    assert(i < 4);
    return _desMotorSpeeds[i];
  }

  void PrintStatus() const  //for debugging purposes
  {
    printf("Quad logic debugging status\n");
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
    printf("\n\n\n");
  }

 private:

  FlightState _state;

  //estimator
  Vec3f _estPos;
  Vec3f _estVel;
  Rotationf _estAtt;
  Vec3f _estAngVel;
  //TODO

  //controllers
  QuadcopterPositionController _posCtrl;
  QuadcopterAttitudeController _attCtr;
  QuadcopterAngularVelocityController _angVelCtrl;
  QuadcopterMixer _mixer;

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

  Timer _timer;
};

}  // namespace Onboard
