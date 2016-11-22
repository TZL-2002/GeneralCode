/* mwm
 * 
 * Hardware Abstraction Matrix: HAMatrix
 *
 */

#pragma once

#include <stdio.h>

#ifdef _MICROCONTROLLER
#include "../matrix/matrix/math.hpp"
template<int M, int N>
using Matrix = matrix::Matrix<float, M, N>;

#else
#include <Eigen/Dense>
#define PCAssert(a) assert((a));
#endif

