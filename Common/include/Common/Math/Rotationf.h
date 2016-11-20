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
*  rotAfter = Rotationf::FromAxisAngle(-Vec3f(p,q,r)*dt)*rotBefore;
*/

#pragma once

#include <stdio.h>
#include "Vec3f.h"

class Rotationf
{
public:
	Rotationf(void){};

	//Note: this assumes you're giving it a unit quaternion. Call Normalise() if not.
	Rotationf(float a, float b, float c, float d)
	{
		_v[0]=a;
		_v[1]=b;
		_v[2]=c;
		_v[3]=d;
	};

	static inline Rotationf Identity(void){return Rotationf(1,0,0,0);};

	Rotationf Inverse(void) const {return Rotationf(_v[0],-_v[1],-_v[2],-_v[3]);}

	//This makes sure we have norm one
	void Normalise(void)
	{
		float n = sqrtf(_v[0]*_v[0]+_v[1]*_v[1]+_v[2]*_v[2]+_v[3]*_v[3]);
		if(n < 1.0e-6f)
		{
			(*this) = Identity();
		}
		else
		{
			for(int i=0; i<4; i++) _v[i] /= n;
		}
	}

	static Rotationf FromAxisAngle(const Vec3f axisAngle)
	{
		const float theta = axisAngle.GetNorm2();
		if(theta < 4.84813681e-6f) return Identity();//less than one arc second :)
		return FromAxisAngle(axisAngle/theta,theta);
	}

	//You must pass a unit vector, no check is made here!
	static inline Rotationf FromAxisAngle(const Vec3f &unitVector, const float &angle)
	{
		return Rotationf(cosf(angle/2.0f),sinf(angle/2.0f)*unitVector.x,sinf(angle/2.0f)*unitVector.y,sinf(angle/2.0f)*unitVector.z);
	}

	static Rotationf FromEulerYPR(const float& y, const float& p, const float& r)
	{//NB! rotation: 3-2-1 yaw,pitch,roll
		Rotationf rot;
		rot[0] = cosf(0.5f*y)*cosf(0.5f*p)*cosf(0.5f*r) + sinf(0.5f*y)*sinf(0.5f*p)*sinf(0.5f*r);
		rot[1] = cosf(0.5f*y)*cosf(0.5f*p)*sinf(0.5f*r) - sinf(0.5f*y)*sinf(0.5f*p)*cosf(0.5f*r);
		rot[2] = cosf(0.5f*y)*sinf(0.5f*p)*cosf(0.5f*r) + sinf(0.5f*y)*cosf(0.5f*p)*sinf(0.5f*r);
		rot[3] = sinf(0.5f*y)*cosf(0.5f*p)*cosf(0.5f*r) - cosf(0.5f*y)*sinf(0.5f*p)*sinf(0.5f*r);
		return rot;
	}

  static Rotationf FromVectorPartOfQuaternion(const Vec3f in)
  {
    float tmp = in.GetNorm2Squared();
    if(tmp > 1.0f) return Rotationf::Identity();
    float a0 = sqrtf(1-tmp);
		return Rotationf(a0,in.x,in.y,in.z);
  }

	// rotation multiplication: r2*r1, corresponds to a rotation r1 followed by rotation r2
	Rotationf operator*(const Rotationf& r1) const
	{
		float c0 = r1[0]*_v[0] - r1[1]*_v[1] - r1[2]*_v[2] - r1[3]*_v[3];
		float c1 = r1[1]*_v[0] + r1[0]*_v[1] + r1[3]*_v[2] - r1[2]*_v[3];
		float c2 = r1[2]*_v[0] - r1[3]*_v[1] + r1[0]*_v[2] + r1[1]*_v[3];
		float c3 = r1[3]*_v[0] + r1[2]*_v[1] - r1[1]*_v[2] + r1[0]*_v[3];

		return Rotationf(c0,c1,c2,c3);
	}

	// rotate a vector forward
	Vec3f operator*(const Vec3f& vec) const
	{
		return Rotate(vec);
	}

	float GetAngle(void) const { return atan2f(Vec3f(_v[1],_v[2],_v[3]).GetNorm2(),_v[0])*2.0f; }

	Vec3f ToVectorPartOfQuaternion(void) const 
	{
		//makes first component positive
		if(_v[0] > 0) return Vec3f(_v[1],_v[2],_v[3]);
		else return Vec3f(-_v[1],-_v[2],-_v[3]);
	};

	void ToEulerYPR(float &y, float &p, float &r) const
	{
		y = atan2f(2.0f*_v[1]*_v[2] + 2.0f*_v[0]*_v[3], _v[1]*_v[1] + _v[0]*_v[0] - _v[3]*_v[3] - _v[2]*_v[2]);
		p = -asin( 2.0f*_v[1]*_v[3] - 2.0f*_v[0]*_v[2]);
		r = atan2f(2.0f*_v[2]*_v[3] + 2.0f*_v[0]*_v[1], _v[3]*_v[3] - _v[2]*_v[2] - _v[1]*_v[1] + _v[0]*_v[0]);
	}

	//for debugging
	void PrintRotationMatrix(void)
	{
		float R[9];
		RotationMatrix(R);
		for(int i=0; i<3; i++)
		{
			for(int j=0; j<3; j++)
			{
				printf("%.3f\t",(float)R[i*3+j]);
			}
			printf("\n");
		}
	}

	float& operator[](unsigned const i){return _v[i];}
	const float& operator[](unsigned const i) const{return _v[i];}


private:

	Vec3f Rotate(const Vec3f& in) const
	{
		float R[9];
		RotationMatrix(R);

		Vec3f ret(R[0]*in.x + R[1]*in.y + R[2]*in.z,
			R[3]*in.x + R[4]*in.y + R[5]*in.z,
			R[6]*in.x + R[7]*in.y + R[8]*in.z);

		return ret;
	}

	Vec3f RotateBackwards(const Vec3f& in) const
	{
		float R[9];
		Inverse().RotationMatrix(R);

		Vec3f ret(R[0]*in.x + R[1]*in.y + R[2]*in.z,
			R[3]*in.x + R[4]*in.y + R[5]*in.z,
			R[6]*in.x + R[7]*in.y + R[8]*in.z);

		return ret;
	}

	void RotationMatrix(float* R) const
	{
		const float r0=_v[0]*_v[0];
		const float r1=_v[1]*_v[1];
		const float r2=_v[2]*_v[2];
		const float r3=_v[3]*_v[3];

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

	float _v[4];
};
