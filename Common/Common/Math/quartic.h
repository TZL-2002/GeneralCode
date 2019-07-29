/***************************************************************************
 *   Copyright (C) 2016 by Саша Миленковић                                 *
 *   sasa.milenkovic.xyz@gmail.com                                         *
 *                                                                         *
 *   This program is free software; you can redistribute it and/or modify  *
 *   it under the terms of the GNU General Public License as published by  *
 *   the Free Software Foundation; either version 2 of the License, or     *
 *   (at your option) any later version.                                   *
 *   This program is distributed in the hope that it will be useful,       *
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         *
 *   GNU General Public License for more details.                          *
 *   ( http://www.gnu.org/licenses/gpl-3.0.en.html )                       *
 *                     *
 *   You should have received a copy of the GNU General Public License     *
 *   along with this program; if not, write to the                         *
 *   Free Software Foundation, Inc.,                                       *
 *   59 Temple Place - Suite 330, Boston, MA  02111-1307, USA.             *
 ***************************************************************************/

/*
 * Modified by Gaurav Jalan @HiPeRLab Berkeley
 * made compatible with "Real" data type
 * Changed function arguments
 * Added new Quartic namespace
 */

#ifndef QUARTIC_H_INCLUDED
#define QUARTIC_H_INCLUDED

namespace Quartic {


const float PI = 3.141592653589793238463;

const float M_2PI = 2*PI;

const float eps= 1e-12;

float tsrt(float in);
double tsqrt(double in);
float tcos(float in);
double tcos(double in);
float tacos(float in);
double tacos(double in);
float tabs(float in);
double tabs(double in);

template<typename Real>
// x - array of size 3
// In case 3 real roots: => x[0], x[1], x[2], return 3
//         2 real roots: x[0], x[1],          return 2
//         1 real root : x[0], x[1] ± i*x[2], return 1
unsigned int solveP3(Real a, Real b, Real c, Real* x);

//---------------------------------------------------------------------------
// solve quartic equation x^4 + a*x^3 + b*x^2 + c*x + d
// Attention - this function returns dynamically allocated array. It has to be released afterwards.

template<typename Real>

unsigned int solve_quartic(const Real& a, const Real& b,
                        const Real& c, const Real& d,
                        Real* root);

}
#endif // QUARTIC_H_INCLUDED


