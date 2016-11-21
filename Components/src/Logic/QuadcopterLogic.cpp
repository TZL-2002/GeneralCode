#include "Components/Logic/QuadcopterLogic.hpp"

using namespace Onboard;


void QuadcopterLogic::Initialise()
{
	//control (tuning) parameters:
	const float posControl_natFreq = 2.0f;
	const float posControl_damping = 0.7f;

	const float attControl_timeConst_xy = 0.5f;//TODO??
	const float attControl_timeConst_z  = 0.5f;//TODO??

	const float angVelControl_timeConst_xy = 0.5f;//TODO??
	const float angVelControl_timeConst_z  = 0.5f;//TODO??

	//physical constants:
	_mass = 0.5f; // TODO??
	const float angVelControl_inertia_xx   = 0.5f;//TODO??
	const float angVelControl_inertia_zz   = 0.5f;//TODO??

	const float quadArmLength = 0.5f; //[m]
	const float propellerTorqueFromThrust = 0.016f;//[N.m/N]
	const int prop0SpinDir = 1;//prop zero spins upwards

    _posCtrl.SetParameters(posControl_natFreq, posControl_damping);
    _attCtr.SetParameters(attControl_timeConst_xy, attControl_timeConst_z);
	_angVelCtrl.SetParameters(angVelControl_timeConst_xy,
			angVelControl_timeConst_z, angVelControl_inertia_xx,
			angVelControl_inertia_zz);
    _mixer.SetParameters(quadArmLength, propellerTorqueFromThrust, prop0SpinDir);

    _timer.Reset();

    _state = FS_DISABLED;
}


void QuadcopterLogic::Run()
{
	//Quadcopter main loop

	//update the estimator
	//TODO


	//Safety checks:
	//TODO: check whether we're getting radio updates

	bool unsafeState = false;
    if(_estPos.z < -1.0f)
    {
    	unsafeState = true;
    }
    //TODO: More state safety checks

    if(unsafeState)
    {
    	_state = FS_PANIC;
    }

	//Run the controller
	if(FS_PANIC == _state)
	{
		for(int i=0; i<4; i++)
		{
            _desMotorForces[i] = 0;
		}
		SendMotorForces();
		return;
	}

	//parse incoming communications, update state
	//TODO

	//Run the controller
	Vec3f const desPos(0,0,1.5f);

    Vec3f const desAcc = _posCtrl.GetDesAcceleration(_estPos, _estVel, desPos);

    Vec3f const desProperAcc = desAcc + Vec3f(0,0,9.81f);
    //Compute total thrust, thrust direction:
    const float totalNormThrust = desProperAcc.GetNorm2();
    Vec3f const desThrustDir = desProperAcc/totalNormThrust;

    //Construct the attitude that would match this desired thrust direction
    Rotationf desAtt;
    {
    	Vec3f const e3(0,0,1);
    	const float angle = acosf(desThrustDir.Dot(e3));//magnitude of desired rotation
    	Vec3f rotAx = desThrustDir.Cross(e3);
    	const float n = rotAx.GetNorm2();
    	if(n < 1e-6f){
    		desAtt = Rotationf::Identity();
    	}
    	else{
    		desAtt = Rotationf::FromRotationVector(rotAx*(angle/n));
    	}
    }

    Vec3f const desAngVel = _attCtr.GetDesiredAngularVelocity(desAtt, _estAtt);
    Vec3f const desTorque = _angVelCtrl.GetDesiredTorques(desAngVel, _estAngVel);

    _mixer.GetMotorForces(totalNormThrust*_mass, desTorque, _desMotorForces);
    return;
}

void QuadcopterLogic::SendMotorForces()
{
	//TODO: in simulation, do nothing, in reality, output over UORB
}
