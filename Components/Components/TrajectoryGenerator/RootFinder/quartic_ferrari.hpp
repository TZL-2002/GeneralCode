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
  - some readibility tweaks (also removes an eclipse warning about braces).
*/

/* Modified the original files from https://github.com/markwmuller/RapidQuadrocopterTrajectories
 Xiangyu Wu (wuxiangyu@berkeley.edu)

Changes:
  - used template to make the codes work on MCU
*/

#pragma once

#include "cubic.hpp"

namespace magnet {
  namespace math {
  template<typename Real>
    inline size_t 
    ferrariQuarticSolve(const Real& a, const Real& b, const Real& c, const Real& d,
			Real& root1, Real& root2, Real& root3, Real& root4)
    {
      Real rts[4];
      Real worst3[3];
      Real qrts[4][3];        /* quartic roots for each cubic root */

      if (d == Real(0.0))
	{
	  root1 = Real(0.0);
	  return cubicSolve(a,b,c,root2,root3,root4) + 1;
	}

      int j;
      int n4[4];
      Real asqinv4;
      Real ainv2;
      Real d4;
      Real yinv2;
      Real v1[4],v2[4],v3[4];
      Real p,q,r;
      Real y;
      Real e,f,esq,fsq,ef;
      Real g,gg,h,hh;

      ainv2 = a*Real(0.5);
      asqinv4 = ainv2*ainv2;
      d4 = d*Real(4.0);

      p = b;
      q = a*c-d4;
      r = (asqinv4 - b)*d4 + c*c;
      size_t n3 = cubicSolve(p,q,r,v3[0],v3[1],v3[2]);
      for (size_t j3 = 0; j3 < n3; ++j3)
	{
	  y = v3[j3];
	  yinv2 = y*Real(0.5);
	  esq = asqinv4 - b - y;
	  fsq = yinv2*yinv2 - d;
	  if ((esq < Real(0.0)) && (fsq < Real(0.0)))
	    n4[j3] = 0;
	  else
	    {
	      ef = -(Real(0.25)*a*y + Real(0.5)*c);
	      if ( ((a > Real(0.0))&&(y > Real(0.0))&&(c > Real(0.0)))
		   || ((a > Real(0.0))&&(y < Real(0.0))&&(c < Real(0.0)))
		   || ((a < Real(0.0))&&(y > Real(0.0))&&(c < Real(0.0)))
		   || ((a < Real(0.0))&&(y < Real(0.0))&&(c > Real(0.0)))
		   ||  (a == Real(0.0))||(y == Real(0.0))||(c == Real(0.0)))
		/* use ef - */
		{
		  if ((b < Real(0.0))&&(y < Real(0.0)))
		    {
		      e = tsqrt(esq);
		      f = ef/e;
		    }
		  else if (d < Real(0.0))
		    {
		      f = tsqrt(fsq);
		      e = ef/f;
		    }
		  else
		    {
		      if (esq > Real(0.0))
			e = tsqrt(esq);
		      else
			e = Real(0.0);
		      if (fsq > Real(0.0))
			f = tsqrt(fsq);
		      else
			f = Real(0.0);
		      if (ef < Real(0.0))
			f = -f;
		    }
		}
	      else
		/* use esq and fsq - */
		{
		  if (esq > Real(0.0))
		    e = tsqrt(esq);
		  else
		    e = Real(0.0);
		  if (fsq > Real(0.0))
		    f = tsqrt(fsq);
		  else
		    f = Real(0.0);
		  if (ef < Real(0.0))
		    f = -f;
		}
	      /* note that e >= Real(0.0) */
	      g = ainv2 - e;
	      gg = ainv2 + e;
	      if ( ((b > Real(0.0))&&(y > Real(0.0)))
		   || ((b < Real(0.0))&&(y < Real(0.0))) )
		{
		  if (((a > Real(0.0)) && (e > Real(0.0)))
		      || ((a < Real(0.0)) && (e < Real(0.0)) ))
		    g = (b + y)/gg;
		  else
		    if (((a > Real(0.0)) && (e < Real(0.0)))
			|| ((a < Real(0.0)) && (e > Real(0.0)) ))
		      gg = (b + y)/g;
		}
	      hh = -yinv2 + f;
	      h = -yinv2 - f;
	      if ( ((f > Real(0.0))&&(y < Real(0.0)))
		   || ((f < Real(0.0))&&(y > Real(0.0))) )
		h = d/hh;
	      else
		if ( ((f < Real(0.0))&&(y < Real(0.0)))
		     || ((f > Real(0.0))&&(y > Real(0.0))) )
		  hh = d/h;

	      bool n1 = quadSolve<Real>(hh,gg,Real(1.0),v1[0],v1[1]);
	      bool n2 = quadSolve<Real>(h,g,Real(1.0),v2[0],v2[1]);
	      n4[j3] = n1*2+n2*2;
	      qrts[0][j3] = v1[0];
	      qrts[1][j3] = v1[1];
	      qrts[n1*2+0][j3] = v2[0];
	      qrts[n1*2+1][j3] = v2[1];
	    }
	  for (j = 0; j < n4[j3]; ++j)
	    rts[j] = qrts[j][j3];

	  worst3[j3] = quarticError(a, b, c, d, rts, n4[j3]);
	} /* j3 loop */

      size_t j3 = 0;
      if (n3 != 1)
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
