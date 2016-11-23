/* mwm
 * 
 */

#pragma once

#ifdef _MICROCONTROLLER
#include "../matrix/matrix/math.hpp"
#else
#include <Eigen/Dense>
#endif

namespace Onboard {
#ifdef _MICROCONTROLLER
//we use the PX4 class
template<int M, int N>
using Matrix = matrix::Matrix<float, M, N>;

template<int M>
using SquareMatrix = matrix::SquareMatrix<float, M>;
#else
template<int M, int N>
using Matrix = Eigen::Matrix<float, M, N>;
template<int M>
using SquareMatrix = Eigen::Matrix<float, M, M>;
//TODO: Test
#endif
}
