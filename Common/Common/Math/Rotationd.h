/* mwm 
*
* A way of representing attitudes, based on the Euler-Rodriguez symmetric parameters (ERSP)
* a.k.a. "quaternion of rotation". Note that Quaternions as such are stupid and used
* only by 18th century mathematicians who hadn't yet invented vector maths.
* If you need to invoke hypercomplex numbers to do classical mechanics, you're doing
* something wrong.
*
* Note that you should call Normalise() every once in a while, so that you're rotations remain
* orthonormal.
*
* BEWARE: Everyone defines rotations differently, take care when interpreting the internals, or
* using it. Construct some test cases and make sure the numbers make sense.
*
* How to integrate (p,q,r) body rates: NOTE THE MINUS!
*  rotAfter = Rotationd::FromAxisAngle(-Vec3d(p,q,r)*dt)*rotBefore;
*/

#pragma once

#include <stdio.h>
#include "Vec3d.h"

class Rotationd
{
public:
	Rotationd(void){};

	//Note: this assumes you're giving it a unit quaternion. Call Normalise() if not.
	Rotationd(double a, double b, double c, double d)
	{
		_v[0]=a;
		_v[1]=b;
		_v[2]=c;
		_v[3]=d;
	};

	static inline Rotationd Identity(void){return Rotationd(1,0,0,0);};

	Rotationd Inverse(void) const {return Rotationd(_v[0],-_v[1],-_v[2],-_v[3]);}

	//This makes sure we have norm one
	void Normalise(void)
	{
		double n = sqrt(_v[0]*_v[0]+_v[1]*_v[1]+_v[2]*_v[2]+_v[3]*_v[3]);
		if(n < 1.0e-6)
		{
			(*this) = Identity();
		}
		else
		{
			for(int i=0; i<4; i++) _v[i] /= n;
		}
	}

	static Rotationd FromAxisAngle(const Vec3d axisAngle)
	{
		const double theta = axisAngle.GetNorm2();
		if(theta < 4.84813681e-6) return Identity();//less than one arc second :)
		return FromAxisAngle(axisAngle/theta,theta);
	}

	//You must pass a unit vector, no check is made here!
	static inline Rotationd FromAxisAngle(const Vec3d &unitVector, const double &angle)
	{
		return Rotationd(cos(angle/2.0),sin(angle/2.0)*unitVector.x,sin(angle/2.0)*unitVector.y,sin(angle/2.0)*unitVector.z);
	}

	static Rotationd FromEulerYPR(const double& y, const double& p, const double& r)
	{//NB! rotation: 3-2-1 yaw,pitch,roll
		Rotationd rot;
		rot[0] = cos(0.5*y)*cos(0.5*p)*cos(0.5*r) + sin(0.5*y)*sin(0.5*p)*sin(0.5*r);
		rot[1] = cos(0.5*y)*cos(0.5*p)*sin(0.5*r) - sin(0.5*y)*sin(0.5*p)*cos(0.5*r);
		rot[2] = cos(0.5*y)*sin(0.5*p)*cos(0.5*r) + sin(0.5*y)*cos(0.5*p)*sin(0.5*r);
		rot[3] = sin(0.5*y)*cos(0.5*p)*cos(0.5*r) - cos(0.5*y)*sin(0.5*p)*sin(0.5*r);
		return rot;
	}

  static Rotationd FromVectorPartOfQuaternion(const Vec3d in)
  {
    double tmp = in.GetNorm2Squared();
    if(tmp > 1.0f) return Rotationd::Identity();
    double a0 = sqrt(1-tmp);
		return Rotationd(a0,in.x,in.y,in.z);
  }

	// rotation multiplication: r2*r1, corresponds to a rotation r1 followed by rotation r2
	Rotationd operator*(const Rotationd& r1) const
	{
		double c0 = r1[0]*_v[0] - r1[1]*_v[1] - r1[2]*_v[2] - r1[3]*_v[3];
		double c1 = r1[1]*_v[0] + r1[0]*_v[1] + r1[3]*_v[2] - r1[2]*_v[3];
		double c2 = r1[2]*_v[0] - r1[3]*_v[1] + r1[0]*_v[2] + r1[1]*_v[3];
		double c3 = r1[3]*_v[0] + r1[2]*_v[1] - r1[1]*_v[2] + r1[0]*_v[3];

		return Rotationd(c0,c1,c2,c3);
	}

	// rotate a vector forward
	Vec3d operator*(const Vec3d& vec) const
	{
		return Rotate(vec);
	}

	double GetAngle(void) const { return atan2(Vec3d(_v[1],_v[2],_v[3]).GetNorm2(),_v[0])*2.0; }

	Vec3d ToVectorPartOfQuaternion(void) const
	{
		//makes first component positive
		if(_v[0] > 0) return Vec3d(_v[1],_v[2],_v[3]);
		else return Vec3d(-_v[1],-_v[2],-_v[3]);
	};

	void ToEulerYPR(double &y, double &p, double &r) const
	{
		y = atan2(2.0*_v[1]*_v[2] + 2.0*_v[0]*_v[3], _v[1]*_v[1] + _v[0]*_v[0] - _v[3]*_v[3] - _v[2]*_v[2]);
		p = -asin(2.0*_v[1]*_v[3] - 2.0*_v[0]*_v[2]);
		r = atan2(2.0*_v[2]*_v[3] + 2.0*_v[0]*_v[1], _v[3]*_v[3] - _v[2]*_v[2] - _v[1]*_v[1] + _v[0]*_v[0]);
	}

	//for debugging
	void PrintRotationMatrix(void)
	{
		double R[9];
		RotationMatrix(R);
		for(int i=0; i<3; i++)
		{
			for(int j=0; j<3; j++)
			{
				printf("%.3f\t",(double)R[i*3+j]);
			}
			printf("\n");
		}
	}

	double& operator[](unsigned const i){return _v[i];}
	const double& operator[](unsigned const i) const{return _v[i];}

private:

	Vec3d Rotate(const Vec3d& in) const
	{
		double R[9];
		RotationMatrix(R);

		Vec3d ret(R[0]*in.x + R[1]*in.y + R[2]*in.z,
			R[3]*in.x + R[4]*in.y + R[5]*in.z,
			R[6]*in.x + R[7]*in.y + R[8]*in.z);

		return ret;
	}

	Vec3d RotateBackwards(const Vec3d& in) const
	{
		double R[9];
		Inverse().RotationMatrix(R);

		Vec3d ret(R[0]*in.x + R[1]*in.y + R[2]*in.z,
			R[3]*in.x + R[4]*in.y + R[5]*in.z,
			R[6]*in.x + R[7]*in.y + R[8]*in.z);

		return ret;
	}

	void RotationMatrix(double* R) const
	{
		const double r0=_v[0]*_v[0];
		const double r1=_v[1]*_v[1];
		const double r2=_v[2]*_v[2];
		const double r3=_v[3]*_v[3];

		R[0] = r0 + r1 - r2 - r3;
		R[1] = 2*_v[1]*_v[2] - 2*_v[0]*_v[3];
		R[2] = 2*_v[1]*_v[3] + 2*_v[0]*_v[2];

		R[3] = 2*_v[1]*_v[2] + 2*_v[0]*_v[3];
		R[4] = r0 - r1 + r2 - r3;
		R[5] = 2*_v[2]*_v[3] - 2*_v[0]*_v[1];

		R[6] = 2*_v[1]*_v[3] - 2*_v[0]*_v[2];
		R[7] = 2*_v[2]*_v[3] + 2*_v[0]*_v[1];
		R[8] = r0 - r1 - r2 + r3;
	}

	double _v[4];

	//double& operator[](uint8_t i){return _v[i];}
	//const double& operator[](uint8_t i) const{return _v[i];}
};
