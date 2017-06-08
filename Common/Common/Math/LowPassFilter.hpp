/*
 * LowPassFilter.hpp
 *
 *  Created on: Jun 7, 2017
 *      Author: saman
 */

#define ONBOARD_LPF_TIME_CONSTANT 0.2;  // between 0 and one, well below the control time constants.

#pragma once
#include <math.h>
#include "Vec3.hpp"

template<typename TYPE_SAMPLE>
class LowPassFilter {
  // sample_rate = 1 / frequency, example: 1/500 when frequency is 500
  // cutoff_freq is a design parameter for low pass filter
 public:
  LowPassFilter(float sample_rate, float time_constant, TYPE_SAMPLE initial_input) {
    _sampleRate = sample_rate;
    _timeConstant = time_constant;
    _prevSample = initial_input;
    _coefficient = SetCoefficient();
  }

  void initialize(TYPE_SAMPLE input){
    _prevSample(input);
  }

  float SetCoefficient(void) const{
    return exp(- _sampleRate / _timeConstant);
  }

  TYPE_SAMPLE apply(TYPE_SAMPLE input){

    if (_coefficient <= 0.0f) {
      // no filtering
      _prevSample = input;
      return input;
  }

    TYPE_SAMPLE output = _coefficient * _prevSample + (1 - _coefficient) * input;

    _prevSample = output;

    return output;
  }

  float GetCutOffFreq(void) const {
    return _timeConstant;
  }

 private:

  float _timeConstant;
  float _sampleRate;
  float _coefficient;
  TYPE_SAMPLE _prevSample;

};

//Instances we care about
typedef LowPassFilter<float> LowPassFilterScalar;
typedef LowPassFilter<Vec3f> LowPassFilterVec;
