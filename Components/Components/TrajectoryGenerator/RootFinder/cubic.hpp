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
  - undef max
  - some readibility tweaks.
*/

/* Modified the original files from https://github.com/markwmuller/RapidQuadrocopterTrajectories
 Xiangyu Wu (wuxiangyu@berkeley.edu)

Changes:
  - used template to make the codes work on MCU
*/

#pragma once

#include <cmath>
#include <limits>
#include <cerrno>
#include "quadratic.hpp"

//WinDef.h defines a max() macro, which screws up compilation here...
#ifdef max
#undef max
#endif

namespace magnet
{
  namespace math
  {
    namespace detail
    {
      template<typename Real>
      inline void
      cubicNewtonRootPolish(const Real& p, const Real& q, const Real& r, Real& root, size_t iterations)
      {
        for (size_t it = 0; it < iterations; ++it)
        {
          Real error = ((root + p) * root + q) * root + r;
          Real derivative = (Real(3.0) * root + 2 * p) * root + q;

          if ((error == 0) || derivative == 0)
            return;

          root -= error / derivative;
        }
      }
    }

    template<typename Real>
    static inline Real tacos(Real in);

    template<typename Real>
    static inline Real tcos(Real in);

    template<typename Real>
    static inline Real tpow(Real base, Real power);

    //Please read  http://linus.it.uts.edu.au/~don/pubs/solving.html
    //For solving cubics like x^3 + p * x^2 + q * x + r == 0
    //This function always returns root1 >= root2 >= root3!
    template<typename Real>
    inline size_t
    cubicSolve(const Real& p, const Real& q, const Real& r, Real& root1, Real& root2, Real& root3)
    {
      static const Real maxSqrt = tsqrt(std::numeric_limits<Real>::max());
//      static const Real maxCubeRoot = tpow(std::numeric_limits<Real>::max(), 1.0 / 3.0); //Unused

      if (r == 0)
      {
        //no constant term, so divide by x and the result is a
        //quadratic, but we must include the trivial x = 0 root
        if (quadraticSolve(p, q, root1, root2))
        {
          root3 = 0;
          if (root1 < root2)
            std::swap(root1, root2);
          if (root2 < 0)
          {
            std::swap(root2, root3);
            if (root1 < 0)
              std::swap(root1, root2);
          }
          return 3;
        }
        else
        {
          root1 = 0;
          return 1;
        }
      }

      if ((p == 0) && (q == 0))
      {
        //Special case
        //Equation is x^3 == -r
        root1 = root2 = root3 = tpow(-r, Real(1.0) / Real(3.0));
        return 3;
      }

      if ((p > maxSqrt) || (p < -maxSqrt))
      {
        //Equation limits to x^3 + p * x^2 == 0
        root1 = -p;
        return 1;
      }

      if (q > maxSqrt)
      {
        //Special case, if q is large and the root is -r/q,
        //The x^3 term is negligble, and all other terms cancel.
        root1 = -r / q;
        return 1;
      }

      if (q < -maxSqrt)
      {
        //Special case, equation is x^3 + q x == 0
        root1 = -tsqrt(-q);
        return 1;
      }

      if ((r > maxSqrt) || (r < -maxSqrt))
      {
        //Another special case
        //Equation is x^3 == -r
        root1 = -tpow(r, Real(1.0) / Real(3.0));
        return 1;
      }

      Real v = r + (Real(2.0) * p * p / Real(9.0) - q) * (p / Real(3.0));

      if ((v > maxSqrt) || (v < -maxSqrt))
      {
        root1 = -p;
        return 1;
      }

      Real uo3 = q / Real(3.0) - p * p / Real(9.0);
      Real u2o3 = uo3 + uo3;

      if ((u2o3 > maxSqrt) || (u2o3 < -maxSqrt))
      {
        if (p == 0)
        {
          if (q > 0)
          {
            root1 = -r / q;
            return 1;
          }

          if (q < 0)
          {
            root1 = -tsqrt(-q);
            return 1;
          }

          root1 = 0;
          return 1;
        }

        root1 = -q / p;
        return 1;
      }

      Real uo3sq4 = u2o3 * u2o3;
      if (uo3sq4 > maxSqrt)
      {
        if (p == 0)
        {
          if (q > 0)
          {
            root1 = -r / q;
            return 1;
          }

          if (q < 0)
          {
            root1 = -tsqrt(-q);
            return 1;
          }

          root1 = 0;
          return 1;
        }

        root1 = -q / p;
        return 1;
      }

      Real j = (uo3sq4 * uo3) + v * v;

      if (j > 0)
      {	  //Only one root (but this test can be wrong due to a
          //catastrophic cancellation in j
          //(i.e. (uo3sq4 * uo3) == v * v)
        Real w = tsqrt(j);
        //Real mcube;
        if (v < 0)
          root1 = tpow(Real(0.5) * (w - v), Real(1.0) / Real(3.0)) - (uo3) * tpow(Real(2.0) / (w - v), Real(1.0) / Real(3.0)) - p / Real(3.0);
        else
          root1 = uo3 * tpow(Real(2.0) / (w + v), Real(1.0) / Real(3.0)) - tpow(Real(0.5) * (w + v), Real(1.0) / Real(3.0)) - p / Real(3.0);

        //We now polish the root up before we use it in other calculations
        detail::cubicNewtonRootPolish(p, q, r, root1, 15);

        //We double check that there are no more roots by using a
        //quadratic formula on the factored problem, this helps when
        //the j test is wrong due to numerical error.

        //We have a choice of either -r/root1, or q -
        //(p+root1)*root1 for the constant term of the quadratic.
        //
        //The division one usually results in more accurate roots
        //when it finds them but fails to detect real roots more
        //often than the multiply.
        if (quadraticSolve(p + root1, -r / root1, root2, root3))
          return 3;
        //
        //However, the multiply detects roots where there are none,
        //the division does not. So we must either accept missing
        //roots or extra roots, here we choose missing roots
        //
        //if (quadSolve(q-(p+root1)*root1, p + root1, 1.0, root2, root3))
        //  return 3;

        return 1;
      }

      if (uo3 >= 0)
      {	  //Multiple root detected
        root1 = root2 = root3 = tpow(v, Real(1.0) / Real(3.0)) - p / Real(3.0);
        return 3;
      }

      Real muo3 = -uo3;
      Real s;
      if (muo3 > 0)
      {
        s = tsqrt(muo3);
        if (p > 0)
          s = -s;
      }
      else
        s = 0;

      Real scube = s * muo3;
      if (scube == 0)
      {
        root1 = -p / Real(3.0);
        return 1;
      }

      Real t = -v / (scube + scube);
      errno = 0;
      Real k = tacos(t) / Real(3.0);
      if(errno){
        k = 0;
      }
      Real cosk = tcos(k);
      root1 = (s + s) * cosk - p / Real(3.0);

      Real sinsqk = Real(1.0) - cosk * cosk;
      if (sinsqk < 0)
        return 1;

      Real rt3sink = tsqrt(Real(3.)) * tsqrt(sinsqk);
      root2 = s * (-cosk + rt3sink) - p / Real(3.0);
      root3 = s * (-cosk - rt3sink) - p / Real(3.0);

      detail::cubicNewtonRootPolish(p, q, r, root1, 15);
      detail::cubicNewtonRootPolish(p, q, r, root2, 15);
      detail::cubicNewtonRootPolish(p, q, r, root3, 15);

      return 3;
    }

    template<>
    inline float tacos<float>(float in) {
      return acosf(in);
    }
    template<>
    inline float tcos<float>(float in) {
      return cosf(in);
    }

    template<>
    inline double tacos<double>(double in) {
      return acos(in);
    }
    template<>
    inline double tcos<double>(double in) {
      return cos(in);
    }
    template<>
    inline float tpow<float>(float base, float power){
      return powf(base, power);
    }
    template<>
    inline double tpow<double>(double base, double power){
      return pow(base, power);
    }

  }
}
