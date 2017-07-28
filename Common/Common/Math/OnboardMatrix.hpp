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

template<int M, int N>
Matrix<M,N> ZeroMatrix() {
  Matrix<M, N> m;
  m.zero();
  return m;
}

template<int M>
SquareMatrix<M> IdentityMatrix() {
  SquareMatrix<M> m;
  m.identity();
  return m;
}

#else
template<int M, int N>
using Matrix = Eigen::Matrix<float, M, N>;
template<int M>
using SquareMatrix = Eigen::Matrix<float, M, M>;

template<int M, int N>
Matrix<M, N> ZeroMatrix() {
  return Matrix<M, N>::Zero();
}

template<int M>
SquareMatrix<M> IdentityMatrix() {
  return SquareMatrix<M>::Identity();
}

#endif
}
