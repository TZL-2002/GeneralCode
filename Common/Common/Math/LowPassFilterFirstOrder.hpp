/*
 * LowPassFilterorder.hpp
 *
 *  Created on: Jun 7, 2017
 *      Author: saman
 */

#pragma once
#include <math.h>
#include "Vec3.hpp"

template<typename TYPE_RATE, typename TYPE_SAMPLE>
class LowPassFilterFirstOrder {

 public:
  LowPassFilterFirstOrder()
      : _coefficient(0.0f) {
    // empty here
  }

  void Initialise(TYPE_RATE samplingPeriod, TYPE_RATE filterTimeConstant,
                  TYPE_SAMPLE initValue) {
    _previousValue = initValue;
    _coefficient = exp(-samplingPeriod / filterTimeConstant);
  }

  TYPE_SAMPLE Apply(TYPE_SAMPLE input) {

    if (_coefficient <= 0.0f) {
      // no filtering
      _previousValue = input;
      return input;
    }

    TYPE_SAMPLE output = _coefficient * _previousValue
        + (1 - _coefficient) * input;

    _previousValue = output;

    return output;
  }

 private:

  TYPE_RATE _coefficient;
  TYPE_SAMPLE _previousValue;

};
