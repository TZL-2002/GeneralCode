/*
 * LowPassFilter.hpp
 *
 *  Created on: Jun 7, 2017
 *      Author: saman
 */

#pragma once
#include <math.h>
#include "Vec3.hpp"

template<typename TYPE_RATE, typename TYPE_SAMPLE>
class LowPassFilter {

 public:
  LowPassFilter()
   : _coefficient(0.0f) {
    // empty here
  }

  void Initialise(TYPE_RATE sample_rate, TYPE_RATE time_constant, TYPE_SAMPLE initial_input){
    _sampleRate = sample_rate;
    _timeConstant = time_constant;
    _prevSample = initial_input;
    _coefficient = SetCoefficient();
  }

  TYPE_SAMPLE Apply(TYPE_SAMPLE input){

    if (_coefficient <= 0.0f) {
      // no filtering
      _prevSample = input;
      return input;
  }

    TYPE_SAMPLE output = _coefficient * _prevSample + (1 - _coefficient) * input;

    _prevSample = output;

    return output;
  }

  TYPE_RATE GetTimeConstant(void) const {
    return _timeConstant;
  }

 private:
  TYPE_RATE SetCoefficient(void) const{
    return exp(- _sampleRate / _timeConstant);
  }

  TYPE_RATE _timeConstant;
  TYPE_RATE _sampleRate;
  TYPE_RATE _coefficient;
  TYPE_SAMPLE _prevSample;

};
