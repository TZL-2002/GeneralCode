#pragma once

#include <vector>
#include <Eigen/Dense>

#include "Common/Math/Vec3.hpp"
#include "Common/Math/Rotation.hpp"

#include "Components/Simulation/SimulationObject.hpp"
#include "Components/Simulation/Motor.hpp"

namespace Simulation
{

class Quadcopter: public SimulationObject
{
public:
	enum
	{
		MOTOR_FR = 0, //front
		MOTOR_LE = 1, //left
		MOTOR_RE = 2, //rear
		MOTOR_RI = 3, //right
	};

	Quadcopter(double mass, Eigen::Matrix<double, 3, 3> inertiaMatrix);
	virtual ~Quadcopter(){};

	//NOTE! You must add them in the order of the enum, above (FR>LE>RE>RI)
	void AddMotor(Vec3d position, Vec3d spinDirection, double minSpeed,
			double maxSpeed, double thrustFromSpeedSqr,
			double torqueFromSpeedSqr, double timeConst, double inertia)
	{
		_motors.push_back(
				Motor(position, spinDirection, minSpeed, maxSpeed,
						thrustFromSpeedSqr, torqueFromSpeedSqr, timeConst,
						inertia));
	}

	void SetThrustCommands(const double motorThrustCommands[4])
	{
		for (int i = 0; i < 4; i++)
		{
			_motorThrustCommands[i] = motorThrustCommands[i];
		}
	}

	virtual void Run(double dt);

	Vec3d GetPosition() const
	{
		return _pos;
	}

	Vec3d GetVelocity() const
	{
		return _vel;
	}

	Rotationd GetAttitude() const
	{
		return _att;
	}

	Vec3d GetAngularVelocity() const
	{
		return _angVel;
	}

	void GetPosition(Vec3d in)
	{
		_pos = in;
	}

	void GetVelocity(Vec3d in)
	{
		_vel = in;
	}

	void GetAttitude(Rotationd in)
	{
		_att = in;
	}

	void GetAngularVelocity(Vec3d in)
	{
		_angVel = in;
	}

private:

	Eigen::Matrix<double, 3, 3> _inertiaMatrix;
	Eigen::Matrix<double, 3, 3> _inertiaMatrixInv;
	double _mass;

	//vehicle state:
	Vec3d _pos;
	Vec3d _vel;
	Rotationd _att;
	Vec3d _angVel;

	std::vector<Motor> _motors;
	double _motorThrustCommands[4];
};

} //namespace Simulation
