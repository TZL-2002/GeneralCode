/* mwm
 * 
 */

#pragma once

#include <stdio.h>

namespace Onboard
{
#ifdef _MICROCONTROLLER
//we use the PX4 class
#include "../matrix/matrix/math.hpp"
template<int M, int N>
using Matrix = matrix::Matrix<float, M, N>;

template<int M>
using SquareMatrix = matrix::SquareMatrix<float, M>;

#else
#include <Eigen/Dense>
#define PCAssert(a) assert((a));
#endif


}
