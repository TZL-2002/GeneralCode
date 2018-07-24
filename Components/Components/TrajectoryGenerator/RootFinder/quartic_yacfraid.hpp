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

/* Modified the original files from https://github.com/markwmuller/RapidQuadrocopterTrajectories
 Xiangyu Wu (wuxiangyu@berkeley.edu)

Changes:
  - used template to make the codes work on MCU
*/

#pragma once

#include "cubic.hpp"
#include "quartic_error.hpp"

namespace magnet {
  namespace math {
    template<typename Real>
    inline size_t 
    yacfraidQuarticSolve(const Real& a, const Real& b, const Real& c, const Real& d,
			 Real& root1, Real& root2, Real& root3, Real& root4)
    {
      int j;
      Real y;
      Real v3[4];
      Real det0,det1,det2,det3;
      Real det0rt,det1rt,det2rt,det3rt;
      Real e,f,g,h,k;
      Real fsq,gsq,hsq,invk;
      Real P,Q,R,U;

      Real rts[4];
      Real worst3[3];
      Real qrts[4][3];        /* quartic roots for each cubic root */

      if (d == Real(0.0))
	{
	  root1 = Real(0.0);
	  return cubicSolve(a,b,c,root2,root3,root4) + 1;
	}

      Real asq = a * a;
      Real acu = a * asq;
      Real b4 = b * Real(4.0);
      size_t n3 = 0;
      int n4[4];

      P = asq * b - b4 * b + Real(2.0) * a * c + Real(16.0) * d ;
      Q = asq * c - b4 * c + Real(8.0) * a * d;
      R = asq * d - c * c;
      U = acu - b4 * a + Real(8.0) * c;
      n4[0] = 0;


      asq = a*a;
      acu = a*asq;
      b4 = b*Real(4.0);
      n3 = 0;

      P = asq*b - b4*b + Real(2.0)*a*c + Real(16.0)*d ;
      Q = asq*c - b4*c + Real(8.0)*a*d;
      R = asq*d - c*c ;
      U = acu - b4*a + Real(8.0)*c;
      n4[0] = 0;
      if (U == Real(0.0))
	{
	  if (P == Real(0.0))
	    {
	      det0 = Real(3.0)*asq - Real(8.0)*b;
	      if (det0 < Real(0.0))
		goto done;
	      det0rt = tsqrt(det0);
	      qrts[0][0] = (-a + det0rt)*Real(0.25);
	      qrts[1][0] = qrts[0][0];
	      qrts[2][0] = (-a - det0rt)*Real(0.25);
	      qrts[3][0] = qrts[2][0];
	      n4[0] = 4;
	      goto done;
	    } /* P=0 */
	  else
	    {
	      det1 = asq*asq - Real(8.0)*asq*b + Real(16.0)*b*b - Real(64.0)*d;
	      if (det1 < Real(0.0))
		goto done;;
	      n4[0] = 0;
	      det1rt =  tsqrt(det1);
	      det2 = Real(3.0)*asq - Real(8.0)*b + Real(2.0)*det1rt;
	      if (det2 >= Real(0.0))
		{
		  det2rt = tsqrt(det2);
		  qrts[0][0] = (-a + det2rt)*Real(0.25);
		  qrts[1][0] = (-a - det2rt)*Real(0.25);
		  n4[0] = 2;
		}
	      det3 = Real(3.0)*asq - Real(8.0)*b - Real(2.0)*det1rt;
	      if (det3 >= Real(0.0))
		{
		  det3rt = tsqrt(det3);
		  qrts[n4[0]++][0] = (-a + det3rt)*Real(0.25);
		  qrts[n4[0]++][0] = (-a - det3rt)*Real(0.25);
		}
	      goto done;
	    } /* P<>0 */
	}

      n3 = cubicSolve(P/U,Q/U,R/U,v3[0], v3[1], v3[2]);
      for (size_t j3 = 0; j3 < n3; ++j3)
	{
	  y = v3[j3];
	  j = 0;
	  k = a + Real(4.0)*y;
	  if (k == Real(0.0))
	    goto donej3;
	  invk = Real(1.0)/k;
	  e = (acu - Real(4.0)*c - Real(2.0)*a*b + (Real(6.0)*asq - Real(16.0)*b)*y)*invk;
	  fsq = (acu + Real(8.0)*c - Real(4.0)*a*b)*invk;
	  if (fsq < Real(0.0))
	    goto donej3;
	  f = tsqrt(fsq);
	  gsq = Real(2.0)*(e + f*k);
	  hsq = Real(2.0)*(e - f*k);
	  if (gsq >= Real(0.0))
	    {
	      g = tsqrt(gsq);
	      qrts[j++][j3] = (-a - f - g)*Real(0.25);
	      qrts[j++][j3] = (-a - f + g)*Real(0.25);
	    }
	  if (hsq >= Real(0.0))
	    {
	      h = tsqrt(hsq);
	      qrts[j++][j3] = (-a + f - h)*Real(0.25);
	      qrts[j++][j3] = (-a + f + h)*Real(0.25);
	    }
	donej3:
	  n4[j3] = j;
	  for (j = 0; j < n4[j3]; ++j)
	    rts[j] = qrts[j][j3];
     
	  worst3[j3] = quarticError(a, b, c, d, rts, n4[j3]);
	} /* j3 loop */
    done:
      size_t j3 = 0;
      if (n3 > 1)
	{
	  if ((n4[1] > n4[j3]) ||
	      ((worst3[1] < worst3[j3] ) && (n4[1] == n4[j3]))) j3 = 1;

	  if ((n4[2] > n4[j3]) ||
	      ((worst3[2] < worst3[j3] ) && (n4[2] == n4[j3]))) j3 = 2;
	}

      root1 = qrts[0][j3];
      root2 = qrts[1][j3];
      root3 = qrts[2][j3];
      root4 = qrts[3][j3];


      return (n4[j3]);
    }
  }
}
