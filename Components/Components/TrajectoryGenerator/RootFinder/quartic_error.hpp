/*  DYNAMO:- Event driven molecular dynamics simulator 
 http://www.marcusbannerman.co.uk/dynamo
 Copyright (C) 2010  Marcus N Campbell Bannerman <m.bannerman@gmail.com>

 This program is free software: you can redistribute it and/or
 modify it under the terms of the GNU General Public License
 version 3 as published by the Free Software Foundation.

 This program is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 GNU General Public License for more details.

 You should have received a copy of the GNU General Public License
 along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/* Slightly modified the original files from https://www.marcusbannerman.co.uk/index.php/downloads.html?func=finishdown&id=20
 Mark W. Mueller (mwm@mwm.im)

Changes: 
  - Removed boost code
  - some readibility tweaks.
*/

/* Modified the original files from https://github.com/markwmuller/RapidQuadrocopterTrajectories
 Xiangyu Wu (wuxiangyu@berkeley.edu)

Changes:
  - used template to make the codes work on MCU
*/

#pragma once

#include <cmath>

template<typename Real>
static inline Real tpow(Real base, Real power);
template<>
inline float tpow<float>(float base, float power){
  return powf(base, power);
}
template<>
inline double tpow<double>(double base, double power){
  return pow(base, power);
}

template<typename Real>
static inline Real tsqrt(Real in);
template<>
inline float tsqrt<float>(float in){
  return sqrtf(in);
}
template<>
inline double tsqrt<double>(double in){
  return sqrt(in);
}

template<typename Real>
static inline Real tabs(Real in);
template<>
inline float tabs<float>(float in){
  return fabsf(in);
}
template<>
inline double tabs<double>(double in){
  return fabs(in);
}

namespace magnet {
namespace math {
template<typename Real>
inline Real quarticError(const Real& a, const Real& b, const Real& c,
		const Real& d, const Real roots[4], const size_t rootCount) {
//      boost::array<Real, 4> errors;
	Real errors[4];

	for (size_t root = 0; root < rootCount; ++root) {
		const Real value = (((roots[root] + a) * roots[root] + b)
				* roots[root] + c) * roots[root] + d;

		if (value == 0) {
			errors[root] = 0;
			continue;
		}

		const Real deriv = ((4 * roots[root] + 3 * a) * roots[root] + 2 * b)
				* roots[root] + c;

		if (deriv != 0)
			errors[root] = tabs(value / deriv);
		else {
			const Real secDeriv = (12 * roots[root] + 6 * a) * roots[root]
					+ 2 * b;
			if (secDeriv != 0)
				errors[root] = tsqrt(tabs(value / secDeriv));
			else {
				const Real thirdDeriv = 24 * roots[root] + 6 * a;
				if (thirdDeriv != 0)
					errors[root] = tpow(Real(tabs(value / thirdDeriv)),
							Real(1.0) / Real(3.0));
				else
					errors[root] = tsqrt(tsqrt(tabs(value) / 24));
			}
		}
	}

	Real err = 0;
	for (unsigned i = 0; i < rootCount; i++) {
		if(errors[i]>err) err = errors[i];
	}
	return err;
//	return *std::max_element(errors.begin(), errors.begin() + rootCount);
}
}
}
