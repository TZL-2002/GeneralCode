#include <Common/Math/Rotation.hpp>
#include <Common/Time/Timer.hpp>
#include <Common/Time/HardwareTimer.hpp>
#include <math.h>
#include <stdio.h>
#include "Common/Math/Matrix.hpp"

void TestTiming(void);
template<typename Real>
void TestRotations(void);

static HardwareTimer hwtimer;

void TestTiming(void) {
  Timer t(&hwtimer);
  int sleepTime = 1;
  printf("Will sleep for %d seconds\n", sleepTime);
  usleep(unsigned(1000000 * sleepTime));

  printf("\tMeasured duration %lfs, or %dus\n", double(t.GetSeconds<float>()),
         int(t.GetMicroSeconds()));
}

template<typename Real>
void TestRotations(void) {
//	Vec3<Real> rotVec(1,0,0);
  Vec3<Real> rotVec(0, 0, Real(M_PI / 2));
  Rotation<Real> rot = Rotation<Real>::FromRotationVector(rotVec);
  Vec3<Real> v(1, 0, 0);

  Vec3<Real> out = rot * v;
  printf("Rot vec = %.3f, %.3f, %.3f\n", double(rotVec.x), double(rotVec.y),
         double(rotVec.z));
  printf("In vec  = %.3f, %.3f, %.3f\n", double(v.x), double(v.y), double(v.z));
  printf("Out     = %.3f, %.3f, %.3f\n", double(out.x), double(out.y),
         double(out.z));
  printf("length  %.3f, %.3f\n", double(v.GetNorm2()), double(out.GetNorm2()));
  printf("=====================\n");

  Vec3<Real> rv, vout;
  Rotation<Real> r1;

  rv = Vec3<Real>(1, 1, 0);
  while (rv.GetNorm2() > Real(M_PI)) {
    printf("REducing\n");
    rv -= 2 * Real(M_PI) * rv / rv.GetNorm2();
  }
  vout = Rotation<Real>::FromRotationVector(rv).ToRotationVector();
  printf("In vec  = %.3f, %.3f, %.3f\n", double(rv.x), double(rv.y),
         double(rv.z));
  printf("Out     = %.3f, %.3f, %.3f\n", double(vout.x), double(vout.y),
         double(vout.z));
  printf("=====================\n");
  return;
}

template<typename Real, int M, int N>
void PrintMatrix(Matrix<Real, M, N> m);

template<typename Real, int M, int N>
void PrintMatrix(Matrix<Real, M, N> m) {
  printf("=====================\n");
  for (int i = 0; i < M; i++) {
    for (int j = 0; j < N; j++) {
      printf("\t%.3f,", double(m(i, j)));
    }
    printf("\n");
  }
}

void TestMatrix(void);
void TestMatrix(void) {
  Matrix<float, 4, 3> m43;
  Matrix<float, 3, 2> m32;

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 3; j++) {
      m43(i, j) = i + 4 * j;
      if ((i + j) % 2) {
        m43(i, j) *= -1;
      }
    }
  }

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 2; j++) {
      m32(i, j) = i + j;
      if ((i * j) % 2) {
        m32(i, j) *= -1;
      }
    }
  }

  Matrix<float, 4, 2> out = m43 * m32;

  printf("Product of \n");
  PrintMatrix<float, 4, 3>(m43);
  printf("and\n");
  PrintMatrix<float, 3, 2>(m32);
  printf("Equals\n");
  PrintMatrix<float, 4, 2>(out);

  SquareMatrix<float, 3> m33;
  m33(0, 0) = 1;
  m33(0, 1) = 1;
  m33(0, 2) = 1;
  m33(1, 0) = 1;
  m33(1, 1) = 2;
  m33(1, 2) = 3;
  m33(2, 0) = 0;
  m33(2, 1) = 6;
  m33(2, 2) = 8;
  SquareMatrix<float, 3> m33Inv = m33.I();

  printf("m33 = \n");
  PrintMatrix<float, 3, 3>(m33);
  printf("inv(m33) = \n");
  PrintMatrix<float, 3, 3>(m33Inv);
}

extern "C" __EXPORT int TestApp_main(int argc, char *argv[]);

int TestApp_main(int argc, char *argv[]) {
  TestRotations<float>();
  TestMatrix();
  TestTiming();
  return 0;
}
