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

#ifdef _MCU
#include <drivers/drv_hrt.h>

#else
#include <chrono>
#include <ctime>
#endif

#ifndef __EXPORT
#define __EXPORT
#endif

class __EXPORT Timer
{
public:
	Timer(void)
	{
		Reset();
	}

	template<typename Real>
	inline Real GetSeconds(void) const
	{
#ifdef _MCU
		return (Real)((hrt_absolute_time() - _lastResetTime_usec)*Real(1e-6)); //from microseconds, to seconds
#else
		return std::chrono::duration<Real>(std::chrono::system_clock::now()-_lastResetTime);
#endif
	}

	inline void Reset(void)
	{
#ifdef _MCU
		_lastResetTime_usec = hrt_absolute_time();
#else
		_lastResetTime = std::chrono::system_clock::now();
#endif
	}

private:

#ifdef _MCU
	uint64_t _lastResetTime_usec;
#else
	std::chrono::time_point<std::chrono::system_clock> _lastResetTime;
#endif

};
