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
            _desMotorSpeeds[i] = 0;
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

	float GetMotorSpeedCmd(unsigned i) const
	{
		assert(i<4);
		return _desMotorSpeeds[i];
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

	float _desMotorSpeeds[4];
	float _mass;//[kg]
	float _propThrustConst;

	Timer _timer;
};

} // namespace Onboard
