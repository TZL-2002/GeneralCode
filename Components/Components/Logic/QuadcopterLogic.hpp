#pragma once

#include "Common/Time/Timer.hpp"

#include "Components/Logic/QuadcopterPositionController.hpp"
#include "Components/Logic/QuadcopterAttitudeController.hpp"
#include "Components/Logic/QuadcopterAngularVelocityController.hpp"
#include "Components/Logic/QuadcopterMixer.hpp"

namespace Onboard
{
class QuadcopterLogic
{
public:
	QuadcopterLogic()
	{
		for(int i=0; i<4; i++)
		{
            _desMotorForces[i] = 0;
		}
		_state = FS_FULLY_AUTONOMOUS;
		_mass = 0;
	}

	void Initialise();

	void Run();

	enum FlightState
	{
		//TODO: add an initial state to enable...
		FS_FULLY_AUTONOMOUS,
		FS_PANIC,//sink, motors always remain off
	};

	void FakeEstimator(Vec3f estPos, Vec3f estVel, Rotationf estAtt,
			Vec3f estAngVel)
	{

		_estPos = estPos;
		_estVel = estVel;
		_estAtt = estAtt;
		_estAngVel = estAngVel;
	}

	void GetMotorForces(float desMotorForcesOut[4]) const
	{
		for (int i = 0; i < 4; i++)
		{
			desMotorForcesOut[i] = _desMotorForces[i];
		}
		return;
	}

private:

    FlightState _state;

	//estimator
	Vec3f _estPos;
	Vec3f _estVel;
	Rotationf _estAtt;
	Vec3f _estAngVel;
	//TODO

	//controllers
	QuadcopterPositionController _posCtrl;
	QuadcopterAttitudeController _attCtr;
	QuadcopterAngularVelocityController _angVelCtrl;
	QuadcopterMixer _mixer;

	float _desMotorForces[4];
	float _mass;//[kg]

	Timer _timer;
};

} // namespace Onboard
