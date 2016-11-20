/*!
 * Copyright 2016 by Muellerlab, UC Berkeley
 */

#pragma once
#include <assert.h>
#include <math.h>
#include <limits>

//! 3D vector class
/*!
 * A 3D vector class, to make passing arguments easier, and allow easy addition etc. of vectors.
 * Could be readily replaced with arrays of doubles, but this would complicate some of the code.
 */
class Vec3d
{
public:
	double x,y,z; //!< the three components of the vector

	Vec3d(void):x(std::numeric_limits<double>::quiet_NaN()),y(std::numeric_limits<double>::quiet_NaN()),z(std::numeric_limits<double>::quiet_NaN()){};//!<Initialises all members to NaN
	Vec3d(double xin,double yin,double zin):x(xin),y(yin),z(zin){};//!< Initialise vector

	//!Getter function, index 0 <-> x, 1 <-> y, 2 <-> z
	inline double operator[](int i) const
	{
		switch(i)
		{
		case 0: return x;
		case 1: return y;
		case 2: return z;
		break;
		}
		//we're doing something wrong if we get here
		assert(0);
		return std::numeric_limits<double>::quiet_NaN();
	}

	//!Setter function, index 0 <-> x, 1 <-> y, 2 <-> z
	inline double & operator[](int i)
	{
		switch(i)
		{
		case 0: return x;
		case 1: return y;
		case 2: return z;
		break;
		}
		//we're doing something wrong if we get here
		assert(0);
		//fail loudly:
		x = y = z = std::numeric_limits<double>::quiet_NaN();
		return x;
	}

	//!Calculate the dot product of two vectors
	inline double Dot(const Vec3d rhs) const {return x*rhs.x + y*rhs.y + z*rhs.z;};

	//!Calculate the cross product of two vectors
	inline Vec3d Cross(const Vec3d rhs) const { return Vec3d(y*rhs.z - z*rhs.y, z*rhs.x - x*rhs.z, x*rhs.y - y*rhs.x);};

	//!Calculate the Euclidean norm of the vector, squared (= sum of squared elements).
	inline double GetNorm2Squared(void) const {return this->Dot(*this);};

	//!Calculate the Euclidean norm of the vector.
	inline double GetNorm2(void) const {return sqrt(GetNorm2Squared());};

	//!Get the unit vector pointing along the same direction as this vector. Will fail for zero vectors.
	Vec3d GetUnitVector(void) const {return (*this)/this->GetNorm2();};

	inline Vec3d operator+(const Vec3d rhs)const {return Vec3d(x+rhs.x,y+rhs.y,z+rhs.z);};
	inline Vec3d operator-(const Vec3d rhs)const {return Vec3d(x-rhs.x,y-rhs.y,z-rhs.z);};
	inline Vec3d operator/(const double rhs)const {return Vec3d(x/rhs,y/rhs,z/rhs);};
};

//Some operator overloading:
inline Vec3d operator*(const double lhs, const Vec3d rhs) {return Vec3d(lhs*rhs.x, lhs*rhs.y, lhs*rhs.z);};
inline Vec3d operator*(const Vec3d lhs, const double rhs) {return Vec3d(lhs.x*rhs, lhs.y*rhs, lhs.z*rhs);};
