#pragma once

namespace Onboard
{

//Takes desired total angular velocity,
class QuadcopterMixer
{
public:
	//prop0SpinDir is +1 if the prop FR spins upwards
	QuadcopterMixer() :
			_l(0), _k(0)
	{
		//nothing here
	}

	void SetParameters(float armLength, float propellerTorqueFromThrust,
			int prop0SpinDir)
	{
		_l = armLength;
		_k = (-prop0SpinDir) * propellerTorqueFromThrust;
	}

	void GetMotorForces(const float desTotalForce, const Vec3f desTorque,
			float desMotorForcesOut[4])
	{
		desMotorForcesOut[0] = - desTorque.y/(2*_l) + desTorque.z/(4*_k) + desTotalForce/4;
		desMotorForcesOut[1] =   desTorque.x/(2*_l) - desTorque.z/(4*_k) + desTotalForce/4;
		desMotorForcesOut[2] =   desTorque.y/(2*_l) + desTorque.z/(4*_k) + desTotalForce/4;
		desMotorForcesOut[3] = - desTorque.x/(2*_l) - desTorque.z/(4*_k) + desTotalForce/4;
		//todo: smart saturation?
		return;
	}

private:
	float _l; //distance from COM to propeller centre
	float _k; //prop constant, [N.m/N]
};

}
;
//namespace Onboard
