/*!
 * Rapid trajectory generation for quadrocopters
 *
 * Copyright 2014 by Mark W. Mueller <mwm@mwm.im>
 *
 * This code is free software: you can redistribute
 * it and/or modify it under the terms of the GNU General Public
 * License as published by the Free Software Foundation, either
 * version 3 of the License, or (at your option) any later version.
 *
 * This code is distributed in the hope that it will
 * be useful, but WITHOUT ANY WARRANTY; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with the code.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "RapidTrajectoryGenerator.h"
#include "RootFinder/quartic.hpp"

#include <algorithm>
#include <limits>

using namespace RapidQuadrocopterTrajectoryGenerator;

template<typename Real>
RapidTrajectoryGenerator<Real>::RapidTrajectoryGenerator(const Vec3<Real> x0, const Vec3<Real> v0, const Vec3<Real> a0, const Vec3<Real> gravity)
{
  //initialise each axis:
  Reset();
  for(int i=0; i<3; i++) _axis[i].SetInitialState(x0[i],v0[i],a0[i]);
  _grav = gravity;
}

template<typename Real>
void RapidTrajectoryGenerator<Real>::SetGoalPosition(const Vec3<Real> in)
{
  for(unsigned i=0;i<3;i++) SetGoalPositionInAxis(i, in[i]);
}

template<typename Real>
void RapidTrajectoryGenerator<Real>::SetGoalVelocity(const Vec3<Real> in)
{
  for(int i=0;i<3;i++) SetGoalVelocityInAxis(i, in[i]);
}

template<typename Real>
void RapidTrajectoryGenerator<Real>::SetGoalAcceleration(const Vec3<Real> in)
{
  for(int i=0;i<3;i++) SetGoalAccelerationInAxis(i, in[i]);
}

template<typename Real>
void RapidTrajectoryGenerator<Real>::Reset(void)
{
  for(int i=0; i<3; i++)
  {
    _axis[i].Reset();
  }
  _tf = 0;
}

//Generate the trajectory:
template<typename Real>
void RapidTrajectoryGenerator<Real>::Generate(const Real timeToFinish)
{
  _tf = timeToFinish;
  for(int i=0;i<3;i++)
  {
    _axis[i].GenerateTrajectory(_tf);
  }
}

template<typename Real>
typename RapidTrajectoryGenerator<Real>::InputFeasibilityResult RapidTrajectoryGenerator<Real>::CheckInputFeasibilitySection(Real fminAllowed, Real fmaxAllowed, Real wmaxAllowed, Real t1, Real t2, Real minTimeSection)
{
  if (t2 - t1 < minTimeSection) return InputIndeterminable;
  //test the acceleration at the two limits:
  if (std::max(GetThrust(t1), GetThrust(t2)) > fmaxAllowed) return InputInfeasibleThrustHigh;
  if (std::min(GetThrust(t1), GetThrust(t2)) < fminAllowed) return InputInfeasibleThrustLow;

  Real fminSqr = 0;
  Real fmaxSqr = 0;
  Real jmaxSqr = 0;

  //Test the limits of the box we're putting around the trajectory:
  for (int i = 0; i < 3; i++)
  {
    Real amin, amax;
    _axis[i].GetMinMaxAcc(amin, amax, t1, t2);

    //distance from zero thrust point in this axis
    Real v1 = amin - _grav[i]; //left
    Real v2 = amax - _grav[i]; //right

    //definitely infeasible:
    if (std::max(pow(v1, 2), pow(v2, 2)) > pow(fmaxAllowed, 2)) return InputInfeasibleThrustHigh;

    if (v1 * v2 < 0)
    {
      //sign of acceleration changes, so we've gone through zero
      fminSqr += 0;
    }
    else
    {
      fminSqr += pow(std::min(fabs(v1), fabs(v2)), 2);
    }

    fmaxSqr += pow(std::max(fabs(v1), fabs(v2)), 2);

    jmaxSqr += _axis[i].GetMaxJerkSquared(t1, t2);
  }

	Real fmin = sqrt(fminSqr);
	Real fmax = sqrt(fmaxSqr);
	Real wBound;
	if (fminSqr > 1e-6)
		wBound = sqrt(jmaxSqr / fminSqr); //the 1e-6 is a divide-by-zero protection
	else
		wBound = std::numeric_limits<Real>::max();

	//definitely infeasible:
	if (fmax < fminAllowed)
		return InputInfeasibleThrustLow;
	if (fmin > fmaxAllowed)
		return InputInfeasibleThrustHigh;

	//possibly infeasible:
	if (fmin < fminAllowed || fmax > fmaxAllowed || wBound > wmaxAllowed) { //indeterminate: must check more closely:
		Real tHalf = (t1 + t2) / 2;
		InputFeasibilityResult r1 = CheckInputFeasibilitySection(fminAllowed,
				fmaxAllowed, wmaxAllowed, t1, tHalf, minTimeSection);

		if (r1 == InputFeasible) {
			//continue with second half
			return CheckInputFeasibilitySection(fminAllowed, fmaxAllowed,
					wmaxAllowed, tHalf, t2, minTimeSection);
		}

		//first section is already infeasible, or indeterminate:
		return r1;
	}

  //definitely feasible:
  return InputFeasible;
}

template<typename Real>
typename RapidTrajectoryGenerator<Real>::InputFeasibilityResult RapidTrajectoryGenerator<Real>::CheckInputFeasibility(Real fminAllowed, Real fmaxAllowed, Real wmaxAllowed, Real minTimeSection)
{
  //required thrust limits along trajectory
  Real t1 = 0;
  Real t2 = _tf;

  return CheckInputFeasibilitySection(fminAllowed, fmaxAllowed, wmaxAllowed, t1, t2, minTimeSection);
}

template<typename Real>
typename RapidTrajectoryGenerator<Real>::StateFeasibilityResult RapidTrajectoryGenerator<Real>::CheckPositionFeasibility(Vec3<Real> boundaryPoint, Vec3<Real> boundaryNormal)
{
  //Ensure that the normal is a unit vector:
  boundaryNormal = boundaryNormal.GetUnitVector();

  //first, we will build the polynomial describing the velocity of the a
  //quadrocopter in the direction of the normal. Then we will solve for
  //the zeros of this, which give us the times when the position is at a
  //critical point. Then we evaluate the position at these points, and at
  //the trajectory beginning and end, to see whether we are feasible.

  //need to check that the trajectory stays inside the safe box throughout the flight:

  //the coefficients of the quartic equation: x(t) = c[0]t**4 + c[1]*t**3 + c[2]*t**2 + c[3]*t + c[4]
  Real c[5] = { 0, 0, 0, 0, 0 };

  for(int dim=0; dim<3; dim++)
  {
    c[0] += boundaryNormal[dim]*_axis[dim].GetParamAlpha() / 24.0; //t**4
    c[1] += boundaryNormal[dim]*_axis[dim].GetParamBeta()  / 6.0; //t**3
    c[2] += boundaryNormal[dim]*_axis[dim].GetParamGamma() / 2.0; //t**2
    c[3] += boundaryNormal[dim]*_axis[dim].GetInitialAcceleration(); //t
    c[4] += boundaryNormal[dim]*_axis[dim].GetInitialVelocity(); //1
  }

  //Solve the roots (we prepend the times 0 and tf):
  Real roots[6];
	roots[0] = 0;
	roots[1] = _tf;

  size_t rootCount;
  if(fabs(c[0]) > 1e-6)
  {
    rootCount = magnet::math::quarticSolve(c[1] / c[0], c[2] / c[0], c[3] / c[0], c[4] / c[0], roots[2], roots[3], roots[4], roots[5]);
  }
  else
  {
    rootCount = magnet::math::cubicSolve(c[2] / c[1], c[3] / c[1], c[4] / c[1], roots[2], roots[3], roots[4]);
  }

	for(unsigned i=0; i<(rootCount+2); i++)
	{
	  //don't evaluate points outside the domain
	  if(roots[i] < 0) continue;
	  if(roots[i] > _tf) continue;

		if((GetPosition(roots[i]) - boundaryPoint).Dot(boundaryNormal) <= 0)
		{
			//touching, or on the wrong side of, the boundary!
			return StateInfeasible;
		}
	}
	return StateFeasible;
}

template<typename Real>
Vec3<Real> RapidTrajectoryGenerator<Real>::GetOmega(Real t, Real timeStep) const
{
  //Calculates the body rates necessary at time t, to rotate the normal vector.
  //The result is coordinated in the world frame, i.e. would have to be rotated into a
  //body frame.
	const Vec3<Real> n0 = GetNormalVector(t);
	const Vec3<Real> n1 = GetNormalVector(t + timeStep);

	const Vec3<Real> crossProd = n0.Cross(n1); //direction of omega, in inertial axes

	if (crossProd.GetNorm2()) return  (acos(n0.Dot(n1))/timeStep)*crossProd.GetUnitVector();
	else return Vec3<Real>(0, 0, 0);
}


