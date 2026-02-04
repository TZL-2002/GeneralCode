#include <memory>
#include <eigen3/Eigen/Dense>
#include <vector>
#include <fstream>
#include <iostream>
#include <sstream>
#include <random> 
#include <algorithm>
#include "Common/Time/ManualTimer.hpp"

#include "Common/Math/Matrix.hpp"
#include "Components/Simulation/Quadcopter_T.hpp"
#include "Components/Simulation/CommunicationsDelay.hpp"
#include "Components/Offboard/SafetyNet.hpp"
#include "Components/Logic/QuadcopterLogic.hpp"
#include "Components/Offboard/QuadcopterController.hpp"
#include "Components/Logic/QuadcopterAngularVelocityController.hpp"
// #include "Components/Logic/QuadcopterMixer.hpp"

using namespace std;
using namespace Offboard;

enum ControllerTypes
{
    CTRL_ONBOARD_UWB,
    CTRL_OFFBOARD_RATES,
    CTRL_OFFBOARD_ACCELERATION,
    CTRL_OFFBOARD_SPEED,
};

template <typename Real>
string toCSV(const Vec3<Real> v)
{
    stringstream ss;
    ss << v.x << "," << v.y << "," << v.z << ",";
    return ss.str();
}

class QuadSimEnv
{
public:
    QuadSimEnv();
    void initialize(double maxTime = 10.0, uint8_t Id = 121);
    void reset(const Vec3d &initPos = Vec3d(0, 0, 0), 
               const double &initYaw = 0.0);
    // void step(const Eigen::Vector3d& action = Eigen::Vector3d(0, 0, 0));
    void randParams(uint8_t Id, bool ifRand);
    void step(const Vec3d &desPos, const Vec3d &desVel, const double &desYaw,
              const Vec3d &worldWindVelo = Vec3d(0, 0, 0),
              const Vec3d &externalForce = Vec3d(0, 0, 0),
              const Vec3d &externalTorque = Vec3d(0, 0, 0));
    bool done() const;
    Eigen::VectorXd getObservation() const;
    Eigen::VectorXd getVehicleState() const;

private:
    double dt;
    double endTime;
    uint8_t vehicleId;
    ManualTimer simTimer;
    std::shared_ptr<Simulation::Quadcopter> quad;
    double cmdRadioChannelDelayTime;
    std::unique_ptr<Simulation::CommunicationsDelay<RadioTypes::RadioMessageDecoded::RawMessage>> cmdRadioChannel;
    uint8_t controllerType;
    Vec3d desiredPosition;
    Timer timerPrint;
    Timer timerPhysics;
    Timer timerOffboardMainLoop;
    double motorMaxSpeed;
    double motorMinSpeed;

    ofstream logfile;
    QuadcopterController ctrl;
    Onboard::QuadcopterConstants vehConsts;
    Vec3d _desPos;
    Vec3d _desVel;
    double _desYaw;
    double _assumedPower;
    double _batteryVoltage;
    double _batteryCurrent;

    Vec3d _cmdAngVel;
    double _cmdThrust;


    // random gen
    std::random_device rd_;
    std::mt19937 random_gen_{rd_()};
    std::uniform_real_distribution<double> uniform_0_1_dist_{0.0, 1.0};
    std::uniform_real_distribution<double> uniform_dist_{-1.0, 1.0};

    std::uniform_real_distribution<double> uniform_50p_dist_{0.5, 1.5};
    std::uniform_real_distribution<double> uniform_40p_dist_{0.6, 1.4};
    std::uniform_real_distribution<double> uniform_30p_dist_{0.7, 1.3};
    std::uniform_real_distribution<double> uniform_20p_dist_{0.8, 1.2};
    std::uniform_real_distribution<double> uniform_10p_dist_{0.9, 1.1};
    std::uniform_real_distribution<double> uniform_5p_dist_{0.95, 1.05};
};