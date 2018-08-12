/*
 * LowPassFilterorder.hpp
 *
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

  void Initialise(TYPE_RATE samplingPeriod,
                  TYPE_RATE cutoffFrequency__rad_per_s, TYPE_SAMPLE initValue) {
    _previousValue = initValue;
    _coefficient = exp(-samplingPeriod * cutoffFrequency__rad_per_s);  //note: this will be very slow on the microcontroller, due to double-precision exp call. However, since we're likely only calling this once, it's not so bad.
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

  TYPE_SAMPLE GetValue() const {
    return _previousValue;
  }

 private:

  TYPE_RATE _coefficient;
  TYPE_SAMPLE _previousValue;

};
