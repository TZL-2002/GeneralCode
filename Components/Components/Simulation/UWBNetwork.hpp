#pragma once
#include <memory>
#include <vector>

#include "UWBRadio.hpp"
#include "Common/Time/Timer.hpp"

//TODO: this needs some concept of noise


namespace Simulation {

/* Simulates a network of UWB radios.
 *
 * Not super sophisticated, but allows to measure distances between
 * different radios.
 */
class UWBNetwork : public SimulationObject {
 public:

  UWBNetwork(BaseTimer* const masterTimer, double communicationPeriod)
      : SimulationObject(masterTimer),
        _commPeriod(communicationPeriod),
        _timeSinceLastRange(masterTimer),
        _currentRangingRequester(0),
        _currentRangingResponder(0) {
  }

  virtual ~UWBNetwork() {
  }

  void AddRadio(std::shared_ptr<UWBRadio> r){
    _radios.push_back(r);
  }

  virtual void Run() {
    //Run individual radios:
    for(auto radio=_radios.begin(); radio!=_radios.end(); radio++){
      (*radio)->Run();
    }

    if (_timeSinceLastRange.GetSeconds<double>() < _commPeriod) {
      return;
    }

    if(!_currentRangingRequester || !_currentRangingResponder) {
      //don't have two active parties, see if anyone wants to initiate range:
      for(auto radio=_radios.begin(); radio!=_radios.end(); radio++){
        if((*radio)->GetUWBNextRangingTargetId()){
          //start a new ranging:
          _currentRangingRequester = (*radio)->GetUWBId();
          _currentRangingResponder = (*radio)->GetUWBNextRangingTargetId();
          break;
        }
      }
      //Generate a new measurement
      _timeSinceLastRange.Reset();
      return;
    }

    //We have a ranging transaction that should be completed:

    //ugly way of finding the two involved radios...
    Vec3d reqTruePos, resTruePos;//true position  of the two radios
    bool haveRequester = false;
    bool haveResponder = false;
    UWBRadio::RangingMeasurement meas;
    for(auto radio=_radios.begin(); radio!=_radios.end(); radio++){
      if((*radio)->GetUWBId() == _currentRangingRequester) {
        reqTruePos = (*radio)->GetUWBPosition();
        haveRequester = true;
      }
      if((*radio)->GetUWBId() == _currentRangingResponder) {
        resTruePos = (*radio)->GetUWBPosition();
        haveResponder = true;
      }
    }

    if(haveRequester && haveResponder){
      double measNoise = 0; //TODO + noise
      meas.range = (reqTruePos + resTruePos).GetNorm2() + measNoise;
      meas.haveNew = true;
      meas.responderId = _currentRangingResponder;

      for(auto radio=_radios.begin(); radio!=_radios.end(); radio++){
        //everyone "hears" the measurement
        (*radio)->SetUWBMeasurement(meas);
      }
    }
    else{
      assert(0);
    }

    _currentRangingRequester = 0;
    _currentRangingResponder = 0;
  }

 private:
  std::vector<std::shared_ptr<UWBRadio> > _radios;
  double _commPeriod;
  Timer _timeSinceLastRange;

  uint8_t _currentRangingRequester;
  uint8_t _currentRangingResponder;

  //TODO double _rangingNoiseStdDev;

};

}  //namespace Simulation
