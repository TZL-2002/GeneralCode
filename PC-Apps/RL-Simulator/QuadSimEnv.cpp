#include "QuadSimEnv.hpp"

template <typename T>
T clamp(T value, T min, T max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

QuadSimEnv::QuadSimEnv() : dt(1.0 / 50.0),
                           endTime(10.0),
                           simTimer(),
                           quad(nullptr),
                           cmdRadioChannelDelayTime(0.03),
                           cmdRadioChannel(new Simulation::CommunicationsDelay<RadioTypes::RadioMessageDecoded::RawMessage>(&simTimer, cmdRadioChannelDelayTime)),
                           controllerType(CTRL_OFFBOARD_RATES),
                           timerPrint(&simTimer),
                           timerPhysics(&simTimer),
                           timerOffboardMainLoop(&simTimer),
                           ctrl(),
                           vehConsts(Onboard::QuadcopterConstants::QuadcopterType::QC_TYPE_PX4_LARGEQUAD)
{
    logfile.open("Logs/Simulation.csv");
}

void QuadSimEnv::initialize(double maxTime, uint8_t Id)
{
    endTime = maxTime;
    vehicleId = Id;
    reset();
}

void QuadSimEnv::randParams(uint8_t Id, bool ifRand)
{   
    // cmdRadioChannelDelayTime = uniform_delay_(random_gen_);
    cmdRadioChannel.reset(new Simulation::CommunicationsDelay<RadioTypes::RadioMessageDecoded::RawMessage>(&simTimer, cmdRadioChannelDelayTime));

    Onboard::QuadcopterConstants::QuadcopterType quadcopterType = Onboard::QuadcopterConstants::GetVehicleTypeFromID(Id);
    vehConsts = Onboard::QuadcopterConstants(quadcopterType);

    double mass = vehConsts.mass;
    double inertia_xx = vehConsts.Ixx;
    double inertia_yy = vehConsts.Iyy;
    double inertia_zz = vehConsts.Izz;
    double armLength = vehConsts.armLength;
    // double armAngle = vehConsts.armAngle;
    double propThrustFromSpeedSqr = vehConsts.propellerThrustFromSpeedSqr;
    double propellerTorqueFromThrust = vehConsts.propellerTorqueFromThrust;
    double motorTimeConst = vehConsts.motorTimeConst;
    double motorInertia = vehConsts.motorInertia;

    double linDragCoeffBx = vehConsts.linDragCoeffBx;
    double linDragCoeffBy = vehConsts.linDragCoeffBy;
    double linDragCoeffBz = vehConsts.linDragCoeffBz;

    double batteryVoltage = 11.7;  // 3-cell LiPo battery voltage

    motorMinSpeed = vehConsts.motorMinSpeed;
    motorMaxSpeed = vehConsts.motorMaxSpeed;

    Vec3d centreOfMassError = Vec3d(0, 0, 0);
    Vec3d linDragCoeffB = Vec3d(linDragCoeffBx, linDragCoeffBy, linDragCoeffBz);
    // Note: Add the Controller Here
    ctrl.SetParameters(vehConsts.posControl_natFreq, 
                        vehConsts.posControl_damping,
                        vehConsts.attControl_timeConst_xy, 
                        vehConsts.attControl_timeConst_z);


    if (ifRand)
    {
        mass *= uniform_5p_dist_(random_gen_);
        inertia_xx *= uniform_5p_dist_(random_gen_);
        inertia_yy *= uniform_5p_dist_(random_gen_);
        inertia_zz *= uniform_5p_dist_(random_gen_);

        linDragCoeffBx *= uniform_5p_dist_(random_gen_);
        linDragCoeffBy *= uniform_5p_dist_(random_gen_);
        linDragCoeffBz *= uniform_5p_dist_(random_gen_);
        linDragCoeffB = Vec3d(linDragCoeffBx, linDragCoeffBy, linDragCoeffBz);

        batteryVoltage *= uniform_10p_dist_(random_gen_);

        vehConsts.mass = mass;
        vehConsts.Ixx = inertia_xx;
        vehConsts.Iyy = inertia_yy;
        vehConsts.Izz = inertia_zz;
        vehConsts.linDragCoeffBx = linDragCoeffBx;
        vehConsts.linDragCoeffBy = linDragCoeffBy;
        vehConsts.linDragCoeffBz = linDragCoeffBz;

        vehConsts.propellerThrustFromSpeedSqr = propThrustFromSpeedSqr;
        vehConsts.propellerTorqueFromThrust = propellerTorqueFromThrust;
        vehConsts.inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;
    }


    // Note: Add Model-based Controller Here

    double propTorqueFromSpeedSqr = vehConsts.propellerTorqueFromThrust * vehConsts.propellerThrustFromSpeedSqr;

    Eigen::Matrix<double, 3, 3> inertiaMatrix;
    inertiaMatrix << inertia_xx, 0, 0, 0, inertia_yy, 0, 0, 0, inertia_zz;

    // Note: Set the Quadcopter Model Here
    quad.reset(new Simulation::Quadcopter(&simTimer, mass, inertiaMatrix, armLength,
                centreOfMassError, motorMinSpeed,
                motorMaxSpeed, propThrustFromSpeedSqr,
                propTorqueFromSpeedSqr, motorTimeConst,
                motorInertia, linDragCoeffB, vehicleId,
                quadcopterType, dt));

    quad->SetBatteryVoltage(batteryVoltage);
    // std::cout << "=========================== Env Reset ============================= " << std::endl;
}

void QuadSimEnv::reset(const Vec3d &initPos, const double &initYaw)
{

    simTimer.ResetMicroseconds(0); // Assuming this is how you reset the timer
    timerPrint.Reset();
    timerPhysics.Reset();
    timerOffboardMainLoop.Reset();
    cmdRadioChannel.reset(new Simulation::CommunicationsDelay<RadioTypes::RadioMessageDecoded::RawMessage>(&simTimer, cmdRadioChannelDelayTime));

    randParams(vehicleId, true);

    Vec3d initVel(0, 0, 0);

    quad->SetPosition(initPos);
    quad->SetVelocity(initVel);
    quad->SetAttitude(Rotationd::FromEulerYPR(initYaw, 0, 0));
    quad->SetAngularVelocity(Vec3d(0, 0, 0));
    quad->SetAccMeas(Vec3d(0, 0, 9.81));

    _batteryCurrent = 0.0;
    _assumedPower = 0.0;

    _cmdAngVel = Vec3d(0, 0, 0);
    _cmdThrust = 0.0;
    _desPos = initPos;
    _desVel = Vec3d(0, 0, 0);
    _desYaw = initYaw;
}

void QuadSimEnv::step(const Vec3d &desPos, const Vec3d &desVel, const double &desYaw,
                      const Vec3d &worldWindVelo,
                      const Vec3d &externalForce, const Vec3d &externalTorque)
{
    simTimer.AdvanceMicroSeconds(uint64_t(dt * 1e6));

    if (timerPrint.GetSeconds<double>() > 1)
    {
        timerPrint.AdjustTimeBySeconds(-1);
    }
    _desPos = desPos;
    _desVel = desVel;
    _desYaw = desYaw;    

    if (timerPhysics.GetSeconds<double>() > dt)
    {

        timerPhysics.AdjustTimeBySeconds(-dt);
        RadioTypes::RadioMessageDecoded::RawMessage rawMsg{};

        // New: Start of the Controller
        // Assumption: the frequency of the controller is the same as the frequency of the simulation
        uint8_t flags = 0;
        ctrl.Run(quad->GetPosition(), quad->GetVelocity(), quad->GetAttitude(),
                 desPos, desVel, Vec3d(0, 0, 0), desYaw,
                 _cmdAngVel, _cmdThrust);
        // std::cout << "C++: Thrust Command: " << _cmdThrust << std::endl;
        // std::cout << "C++: Ang. Velo Command: " << _cmdAngVel.x << ", " << _cmdAngVel.y << ", " << _cmdAngVel.z << std::endl;
        // std::cout << "C++: Cur Pos: " << quad->GetPosition().x << ", " << quad->GetPosition().y << ", " << quad->GetPosition().z << std::endl;
        // std::cout << "C++: Cur Att: " << quad->GetAttitude().ToEulerYPR().x << ", " << quad->GetAttitude().ToEulerYPR().y << ", " << quad->GetAttitude().ToEulerYPR().z << std::endl;


        RadioTypes::RadioMessageDecoded::CreateRatesCommand(flags,
                                                            float(_cmdThrust),
                                                            Vec3f(_cmdAngVel),
                                                            rawMsg.raw);

        TelemetryPacket::data_packet_t dataPacketRaw1, dataPacketRaw2, dataPacketRaw3, dataPacketRaw4;
        quad->GetTelemetryDataPackets(dataPacketRaw1, dataPacketRaw2, dataPacketRaw3, dataPacketRaw4);

        TelemetryPacket::TelemetryPacket dataPacket;
        TelemetryPacket::DecodeTelemetryPacket(dataPacketRaw1, dataPacket);
        TelemetryPacket::DecodeTelemetryPacket(dataPacketRaw2, dataPacket);

        // add message to command radio queue
        cmdRadioChannel->AddMessage(rawMsg);

        quad->SetExternalForce(externalForce);
        quad->SetExternalTorque(externalTorque);
        quad->SetWorldWindVelo(worldWindVelo);


        _batteryVoltage = quad->GetBatteryVoltage();
        _batteryCurrent = quad->GetBatteryCurrent();
        _assumedPower = quad->GetAssumedPower();
        // std::cout << "C++: Battery Voltage: " << _batteryVoltage << std::endl;
        // std::cout << "C++: Battery Current: " << _batteryCurrent << std::endl;
        quad->Run();

    } // main loop
    /* std::cout << "[QuadSimEnvCpp::Step] Current simulation time: "
            << simTimer.GetSeconds<double>() << " seconds." << std::endl;*/

    if (cmdRadioChannel->HaveNewMessage())
    {
        quad->SetCommandRadioMsg(cmdRadioChannel->GetMessage());
    }
    /* std::cout << "[QuadSimEnvCpp::Message] Current simulation time: "
              << simTimer.GetSeconds<double>() << " seconds." << std::endl;*/
}

bool QuadSimEnv::done() const
{
    bool done = false;
    done |= simTimer.GetSeconds<double>() >= endTime;
    // check if quad is out of bounds
    if (quad->GetPosition().z >= 10.0)
    {
        done = true;
        // std::cout << "[QuadSimEnv] Quad is out of Z-bounds." << std::endl;
        // std::cout << "[QuadSimEnv] Quad speed: " << quad->GetVelocity().x << ", " << quad->GetVelocity().y << ", " << quad->GetVelocity().z << std::endl;
    }
    if (std::abs(quad->GetPosition().x) >= 5 || std::abs(quad->GetPosition().y) >= 5)
    {
        done = true;
        // std::cout << "[QuadSimEnv] Quad is out of X-Y-bounds." << std::endl;
        // std::cout << "[QuadSimEnv] Quad speed: " << quad->GetVelocity().x << ", " << quad->GetVelocity().y << ", " << quad->GetVelocity().z << std::endl;
    }
    return done;
}

Eigen::VectorXd QuadSimEnv::getObservation() const
{
    Eigen::VectorXd obs(21);
    

    // double normMotorSpeed0 = 2 * (quad->GetMotorSpeed(0) - vehConsts.motorMinSpeed) / (vehConsts.motorMaxSpeed - vehConsts.motorMinSpeed) - 1;
    // double normMotorSpeed1 = 2 * (quad->GetMotorSpeed(1) - vehConsts.motorMinSpeed) / (vehConsts.motorMaxSpeed - vehConsts.motorMinSpeed) - 1;
    // double normMotorSpeed2 = 2 * (quad->GetMotorSpeed(2) - vehConsts.motorMinSpeed) / (vehConsts.motorMaxSpeed - vehConsts.motorMinSpeed) - 1;
    // double normMotorSpeed3 = 2 * (quad->GetMotorSpeed(3) - vehConsts.motorMinSpeed) / (vehConsts.motorMaxSpeed - vehConsts.motorMinSpeed) - 1;

    // Observation:21-Dimension, available for both the Policy Network and Internal Model
    obs <<  quad->GetPosition().x-_desPos.x,            quad->GetPosition().y-_desPos.y,            quad->GetPosition().z-_desPos.z,  // position error
            quad->GetAttitude().ToEulerYPR().x-_desYaw, quad->GetAttitude().ToEulerYPR().y,         quad->GetAttitude().ToEulerYPR().z,// Euler Angles (Yaw-Pitch-Roll)
            quad->GetVelocity().x-_desVel.x,            quad->GetVelocity().y-_desVel.y,            quad->GetVelocity().z-_desVel.z, // velocity error (X-Y-Z)
            quad->GetAngularVelocity().x/(2*M_PI),      quad->GetAngularVelocity().y/(2*M_PI),      quad->GetAngularVelocity().z/(2*M_PI), // angular velocity (X-Y-Z)
            quad->GetAccMeas().x / 9.81,                quad->GetAccMeas().y / 9.81,                quad->GetAccMeas().z / 9.81, // acceleration (X-Y-Z)
            _batteryVoltage / 11.7 - 1,                 _batteryCurrent / 50 - 1,                            
            _cmdThrust/9.81,                            _cmdAngVel.x/(2*M_PI),                      _cmdAngVel.y/(2*M_PI),                  _cmdAngVel.z/(2*M_PI); // commanded thrust and angular velocity (X-Y-Z)
            
            // _action,
    
    // printf("IMU readings: %f, %f, %f\n", quad->GetAccMeas().x / 9.81, quad->GetAccMeas().y / 9.81, quad->GetAccMeas().z / 9.81);
    // check if obs is finite
    for (int i = 0; i < obs.size(); ++i)
    {
        if (!std::isfinite(obs[i]))
        {
            obs[i] = 0.0;
        }
        if (std::isnan(obs[i]))
        {
            obs[i] = 0.0;
        }
    }

    if (obs[3] > M_PI) {
        obs[3] -= 2*M_PI;
    }
    if (obs[3] < -M_PI) {
        obs[3] += 2*M_PI;
    }

    return obs;
}

Eigen::VectorXd QuadSimEnv::getVehicleState() const
{
    Eigen::VectorXd state(18);
    state << quad->GetPosition().x, quad->GetPosition().y, quad->GetPosition().z,  // position
        quad->GetAttitude().ToEulerYPR().x, quad->GetAttitude().ToEulerYPR().y, quad->GetAttitude().ToEulerYPR().z, // attitude (Y-P-R)
        quad->GetVelocity().x, quad->GetVelocity().y, quad->GetVelocity().z,        // velocity
        quad->GetAngularVelocity().x, quad->GetAngularVelocity().y, quad->GetAngularVelocity().z, // angular velocity (R-P-Y)
        quad->GetAccMeas().x, quad->GetAccMeas().y, quad->GetAccMeas().z, // acceleration (X-Y-Z)
        _batteryVoltage, _batteryCurrent, _assumedPower;
    for (int i = 0; i < state.size(); ++i)
    {
        if (!std::isfinite(state[i]))
        {
            state[i] = 0.0;
        }
    }
    return state;
}