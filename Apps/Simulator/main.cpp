#include <eigen3/Eigen/Dense>
#include "Components/Simulation/Quadcopter.hpp"

int main(void)
{
	const double dt = 0.001f; //run the simulation at 1kHz
	const double endTime = 10.0f; //[s]

	//create the quadcopter:
	double const mass = 0.05; //TODO
	double const inertia_xx = 0.05; //TODO
	double const inertia_yy = 0.05; //TODO
	double const inertia_zz = 0.05; //TODO

	Eigen::Matrix<double, 3, 3> inertiaMatrix;
	inertiaMatrix << inertia_xx, 0, 0,
			         0, inertia_yy, 0,
					 0, 0, inertia_zz;

	Simulation::Quadcopter _quad(mass, inertiaMatrix);

	printf("Starting simulation\n");
	double t = 0;
	while(t<endTime)
	{
		_quad.Run(dt);

		t+= dt;
	}
	printf("Done.\n");
}

