/* Hardware Abstraction Timer
 * A clock you can use in the onboard code to get the time.
 * mwm
 *
 * A simple clock. In simulation, you must slave it to the simulation timer.
 * on the px4, should have microsecond precision, and wraps only after approx.
 * 2^64 microseconds (-> a VERY long time).
 *
 */

#pragma once

#include <stdint.h>

#ifdef _MICROCONTROLLER
#include <drivers/drv_hrt.h>

#else
#include <chrono>
#include <ctime>
#include <ratio>
#endif

#ifndef __EXPORT
#define __EXPORT
#endif

class __EXPORT Timer {
 public:
  Timer(void)
#ifdef _MICROCONTROLLER
        :_lastResetTime_usec(0)
        {
#else
        {
#endif
    Reset();
  }

  template<typename Real>
  Real GetSeconds(void) const {
    return (Real) (GetMicroSeconds() * Real(1e-6));  //from microseconds, to seconds
  }

  uint64_t GetMicroSeconds(void) const {
#ifdef _MICROCONTROLLER
    return (hrt_absolute_time() - _lastResetTime_usec);
#else
    return std::chrono::duration_cast < std::chrono::microseconds
        > (std::chrono::steady_clock::now() - _lastResetTime).count();
#endif
  }

  void Reset(void) {
#ifdef _MICROCONTROLLER
    _lastResetTime_usec = hrt_absolute_time();
#else
    _lastResetTime = std::chrono::steady_clock::now();
#endif
  }

 private:

#ifdef _MICROCONTROLLER
  uint64_t _lastResetTime_usec;
#else
  std::chrono::time_point<std::chrono::steady_clock> _lastResetTime;
#endif

};
