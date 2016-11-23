#include <Eigen/Dense>
#include "Components/Simulation/Quadcopter.hpp"

#include <fstream>

using namespace std;

string toCSV(const Vec3d v)
{
	stringstream ss;
	ss << v.x << "," << v.y << "," << v.z << ",";
	return ss.str();
}

int main(void)
{
	const double dt = 0.001f; //run the simulation at 1kHz
	const double endTime = 5.0f; //[s]

	//create the quadcopter:
	double const mass = 0.028; //[kg]
	double const inertia_xx = 16e-6; //[kg.m*2]
	double const inertia_yy = inertia_xx; //[kg.m*2]
	double const inertia_zz = 29e-6; //[kg.m*2]
	double armLength = 46e-3; //[m]
	double motorMinSpeed = 400; //rad/s
	double motorMaxSpeed = 2700; //rad/s
	double propThrustFromSpeedSqr = (6.8181e-8); //N/(rad/s)**2
	double propTorqueFromSpeedSqr = propThrustFromSpeedSqr * 0.005964552;
	double motorTimeConst = 0.005; //totally made up.
	double motorInertia = 4.2e-8;

	Eigen::Matrix<double, 3, 3> inertiaMatrix;
	inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;

	Simulation::Quadcopter quad(mass, inertiaMatrix, armLength, motorMinSpeed,
			motorMaxSpeed, propThrustFromSpeedSqr, propTorqueFromSpeedSqr,
			motorTimeConst, motorInertia);

	quad.SetPosition(Vec3d(1,0,0));

	ofstream logfile;
	logfile.open("Logs/Simulation.csv");

	printf("Starting simulation\n");
	double t = 0;
	double nextPrintTime = 0;
	while (t < endTime)
	{
		quad.Run(dt);

		t += dt;
		if (t > nextPrintTime)
		{
			nextPrintTime += 1;
			printf("Current sim time = %fs\n", t);
		}
		//Write the simulation state to a file:
		logfile << t << ",";
		logfile << toCSV(quad.GetPosition());
		logfile << toCSV(quad.GetVelocity());
		logfile << toCSV(quad.GetAttitude().ToEulerYPR());
		logfile << toCSV(quad.GetAngularVelocity());
		logfile << quad.GetMotorForce(0) << ",";
		logfile << quad.GetMotorForce(1) << ",";
		logfile << quad.GetMotorForce(2) << ",";
		logfile << quad.GetMotorForce(3) << ",";
		logfile << "\n";
	}
	printf("Done.\n");
	logfile.close();
}

