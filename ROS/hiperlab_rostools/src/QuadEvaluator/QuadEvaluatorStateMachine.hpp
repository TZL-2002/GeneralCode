#pragma once

#include "ros/ros.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/QuadcopterController.hpp"
#include "Components/Offboard/SafetyNet.hpp"
#include "Components/Logic/QuadcopterConstants.hpp"

#include "hiperlab_rostools/mocap_output.h"
#include "hiperlab_rostools/estimator_output.h"
#include "hiperlab_rostools/radio_command.h"
#include "hiperlab_rostools/joystick_values.h"
#include "hiperlab_rostools/telemetry.h"

namespace Offboard {

class QuadEvaluatorStateMachine {
 public:
  enum FlightStage {
    StageWaitForStart,
    StageTakeoff,
    StageSettle,
    StageRunAveraging,
    StageLanding,
    StageComplete,
    StageEmergency,
  };

  QuadEvaluatorStateMachine();

  bool GetIsEstInitialized(void) const {
    return _est->GetIsInitialized();
  }

  bool GetIsReadyToExit(void) const {
    return _vehicleIsReadyForProgramToExit;
  }

  void Initialize(int id, std::string name, ros::NodeHandle &n,
                  BaseTimer* timer, double systemLatencyTime);

  void CallbackEstimator(const hiperlab_rostools::mocap_output& msg);
  void CallbackTelemetry(const hiperlab_rostools::telemetry& msg);

  void Run(bool shouldStart, bool shouldStop);

  void PublishEstimate(MocapStateEstimator::MocapEstimatedState estState);

  hiperlab_rostools::radio_command RunControllerAndUpdateEstimator(
      MocapStateEstimator::MocapEstimatedState estState, Vec3d desPos,
      Vec3d desVel, Vec3d desAcc, float desYaw);

  void SetDesiredPosition(Vec3d newPos) {
    _desiredPosition = newPos;
  }

  void SetExternalPanic() {
    _safetyNet->SetUnsafe();
  }

  void SetMass(double m){
    _mass = m;
  }

  void PrintResults();

 private:
  bool HaveLowBattery() const {
    return _lastTelWarnings & TelemetryPacket::WARN_LOW_BATT;
  }
  int _id;
  std::shared_ptr<MocapStateEstimator> _est;
  double _systemLatencyTime;  //[s] as used by estimator
  std::shared_ptr<QuadcopterController> _ctrl;
  std::shared_ptr<SafetyNet> _safetyNet;
  std::string _name;

  std::shared_ptr<ros::Subscriber> _subMocap, _subTelemetry;
  std::shared_ptr<ros::Publisher> _pubEstimate, _pubCmd;

//state info:
  FlightStage _flightStage, _lastFlightStage;
  std::shared_ptr<Timer> _stageTimer;  //keep track of time we've been in current stage

  volatile uint8_t _lastTelWarnings;

  Vec3d _initPosition;
  Vec3d _desiredPosition;
  bool _vehicleIsReadyForProgramToExit;

  enum{
    NUM_YAW_ANGLES = 5,
  };

  struct {
    void Reset() {
      sum_f0 = sum_f1 = sum_f2 = sum_f3 = 0;
      numCounts = 0;
    }
    void Stop() {
      avg_f0 = sum_f0 / numCounts;
      avg_f1 = sum_f1 / numCounts;
      avg_f2 = sum_f2 / numCounts;
      avg_f3 = sum_f3 / numCounts;
      printf("%d,",int(numCounts));
    }
    void Update(double f[4]) {
      sum_f0 += f[0];
      sum_f1 += f[1];
      sum_f2 += f[2];
      sum_f3 += f[3];
      numCounts++;
    }
    double sum_f0, sum_f1, sum_f2, sum_f3;
    unsigned numCounts;
    double avg_f0, avg_f1, avg_f2, avg_f3;
  } _motorForceAverager[NUM_YAW_ANGLES];

  struct Vec3dAverager {
    void Reset() {
      sumVals = Vec3d(0, 0, 0);
      avgVal = Vec3d(0, 0, 0);
      numCounts = 0;
    }
    void Stop() {
      avgVal = sumVals / numCounts;
      printf("%d,",int(numCounts));
    }
    void Update(Vec3d pos) {
      sumVals += pos;
      numCounts++;
    }
    Vec3d sumVals;
    Vec3d avgVal;
    unsigned numCounts;
  };

  Vec3dAverager _avgPosMeas[NUM_YAW_ANGLES];
  Vec3dAverager _avgAttMeas[NUM_YAW_ANGLES];
  Vec3dAverager _positionAverager[NUM_YAW_ANGLES];
  Vec3dAverager _avgRateGyro, _avgAcc;

  double _lastTelForces[4];
  Vec3d _lastMocapPos, _lastMocapAtt;
  Vec3d _lastTelRateGyro, _lastTelAcc;

  unsigned _flightAvgPeriodCounter;
  double _timeSettle, _timeAverage;
  double _mass;
};

}  // namespace Offboard
