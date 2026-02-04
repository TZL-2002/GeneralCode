#include <iostream>
#include <thread>

#include "ros/ros.h"

#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/Time/HardwareTimer.hpp"
#include "Common/Math/Rotation.hpp"
#include "Common/Math/Matrix.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/SafetyNet.hpp"
#include "Components/Logic/QuadcopterConstants.hpp"
#include "Components/Offboard/QuadcopterController.hpp"

#include "hiperlab_rostools/mocap_output.h"
#include "hiperlab_rostools/estimator_output.h"
#include "hiperlab_rostools/radio_command.h"
#include "hiperlab_rostools/joystick_values.h"

using namespace std;

/* Variables */
const double mainLoopFrequency = 100;   // Hz
const double systemLatencyTime = 30e-3; // latency in measurements & commands[s]
bool shouldStart = false;
bool shouldStop = false;
bool shouldYFlight = false;
bool shouldZFlight = false;
bool should3DFlight = false;
float joystickValues[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // joystick 4 axis values
bool vehicleIsReadyForProgramToExit = false;
enum FlightStage
{
    StageWaitForStart,
    StageSpoolUp,
    StageTakeoff,
    StageFlight,
    StageYFlight,
    Stage3DFlight,
    // StageZFlight,
    StageLanding,
    StageComplete,
    StageEmergency,
};
FlightStage flightStage, lastFlightStage;

// States
Vec3d desPos(0.5, 0, 1.5);
Vec3d initPos(0, 0, 0);
float desYaw = 0 * M_PI / 180.0;
float desPitch = 0 * M_PI / 180.0;

/* Classes */
shared_ptr<Offboard::MocapStateEstimator> est;
Offboard::SafetyNet safetyNet;
std::shared_ptr<Offboard::QuadcopterController> ctrl;

/* Functions */
void cap(float &val, float limit[2])
{
    if (val < limit[0]){
        val = limit[0];
    }
    else if (val > limit[1]){
        val = limit[1];
    }
}

/* ROS callbacks */
void callback_joystick(const hiperlab_rostools::joystick_values &msg)
{
    shouldStart = msg.buttonStart > 0;
    shouldStop = msg.buttonRed > 0;
    shouldYFlight = msg.buttonBlue > 0;
    // shouldZFlight = msg.buttonYellow > 0;
    should3DFlight = msg.buttonYellow > 0;
    for (int i = 0; i < 4; i++)
    {
        joystickValues[i] = msg.axes[i];
    }
}

void callback_estimator(const hiperlab_rostools::mocap_output &msg)
{
    if (est->GetID() == msg.vehicleID)
    {
        est->UpdateWithMeasurement(Vec3d(msg.posx, msg.posy, msg.posz), Rotationd(msg.attq0, msg.attq1, msg.attq2, msg.attq3));
    }
}

/* ROS spinner */
void rosThreadFn()
{
    ros::spin();
}

/* Rates controller */
hiperlab_rostools::radio_command RunCtrl(Offboard::MocapStateEstimator::MocapEstimatedState estState, Vec3d desPos, Vec3d desVel, Vec3d desAcc, float desYaw)
{
    Vec3d cmdAngVel;
    double cmdThrust;
    ctrl->Run(estState.pos, estState.vel, estState.att, desPos, desVel, desAcc, desYaw, cmdAngVel, cmdThrust);

    // convert att (quaternion) to rotation matrix here
    // double R[9]; 
    // estState.att.GetRotationMatrix(R);
    
    //Tell the estimator:
    est->SetPredictedValues(
        cmdAngVel,
        (estState.att * Vec3d(0, 0, 1) * cmdThrust - Vec3d(0, 0, 9.81)));
  
    //Create and return the radio command
    uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
    RadioTypes::RadioMessageDecoded::CreateRatesCommand(0, float(cmdThrust), Vec3f(cmdAngVel), rawMsg);
    hiperlab_rostools::radio_command cmdMsg;
    for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
      cmdMsg.raw[i] = rawMsg[i];
    }
    cmdMsg.debugvals[0] = float(cmdThrust);
    cmdMsg.debugvals[1] = float(cmdAngVel.x);
    cmdMsg.debugvals[2] = float(cmdAngVel.y);
    cmdMsg.debugvals[3] = float(cmdAngVel.z);
    // cmdMsg.debugvals[0] = float(estState.att[0]);
    // cmdMsg.debugvals[1] = float(estState.att[1]);
    // cmdMsg.debugvals[2] = float(estState.att[2]);
    // cmdMsg.debugvals[3] = float(estState.att[3]);
    // // save rotation matrix to debugvals
    // cmdMsg.debugvals[4] = float(R[0]);
    // cmdMsg.debugvals[5] = float(R[1]);
    // cmdMsg.debugvals[6] = float(R[2]);
    // cmdMsg.debugvals[7] = float(R[3]);
    // cmdMsg.debugvals[8] = float(R[4]);
    // cmdMsg.debugvals[9] = float(R[5]);
    // cmdMsg.debugvals[10] = float(R[6]);
    // cmdMsg.debugvals[11] = float(R[7]);
    // cmdMsg.debugvals[12] = float(R[8]);
    cmdMsg.debugtype = RadioTypes::externalRatesCmd;
    return cmdMsg;
  }

/* Main loop */
int main(int argc, char **argv)
{
    /* Get vehicle ID */
    if (argc < 2)
    {
        printf("ERROR: Must specify the vehicle ID and tilt controller type\n");
        return -1;
    }
    const int vehicleId = atol(argv[1]);
    if (vehicleId <= 0 || vehicleId > 255)
    {
        printf("ERROR: invalid vehicle ID\n");
        return -1;
    }

    /* ROS setup */
    ros::init(argc, argv, "quad_mocap_control" + std::to_string(vehicleId));
    ros::NodeHandle n;
    ros::Subscriber subMocap = n.subscribe("mocap_output" + std::to_string(vehicleId), 1, callback_estimator);
    ros::Subscriber subJoystick = n.subscribe("joystick_values", 1, callback_joystick);
    ros::Publisher pubEstimate = n.advertise<hiperlab_rostools::estimator_output>("estimator" + std::to_string(vehicleId), 1);
    ros::Publisher pubCmd = n.advertise<hiperlab_rostools::radio_command>("radio_command" + std::to_string(vehicleId), 1);

    /* Estimator and controller setup */
    HardwareTimer timer;
    est.reset(new Offboard::MocapStateEstimator(&timer, vehicleId, systemLatencyTime));
    Onboard::QuadcopterConstants::QuadcopterType quadcopterType = Onboard::QuadcopterConstants::GetVehicleTypeFromID(vehicleId);
    Onboard::QuadcopterConstants vehConsts(quadcopterType);
    ctrl.reset(new Offboard::QuadcopterController());
    ctrl->SetParameters(vehConsts.posControl_natFreq,
                        vehConsts.posControl_damping,
                        vehConsts.attControl_timeConst_xy,
                        vehConsts.attControl_timeConst_z);

    /* Main loop setup */
    ros::Rate loop_rate(mainLoopFrequency);
    Timer emergencyTimer(&timer);
    double const EMERGENCY_BUTTON_PERIOD = 0.5; // if you hold the land button down, it triggers an emergency.

    /* Start ROS spinner */
    thread rosThread(rosThreadFn);

    /* Wait for Mocap */
    cout << "Waiting for estimator init...\n";
    while (ros::ok())
    {
        loop_rate.sleep();
        if (est->GetIsInitialized())
        {
            break;
        }
    }
    cout << "Est initialized.\n";

    /* Wait for joystick start button */
    cout << "Waiting for joystick start button...\n";
    while (ros::ok())
    {
        loop_rate.sleep();
        if (shouldStart)
        {
            // force to release button:
            while (shouldStart)
            {
                loop_rate.sleep();
            }
            break;
        }
    }
    cout << "Continuing. Hit start again to take off.\n";

    /* Enter flight loop */
    Timer stageTimer(&timer);
    while (ros::ok())
    {
        loop_rate.sleep();
        /* Manual vehicle shutdown */
        if (!shouldStop)
        {
            emergencyTimer.Reset();
        }
        if (emergencyTimer.GetSeconds<double>() > EMERGENCY_BUTTON_PERIOD)
        {
            printf("Panic button!\n");
            safetyNet.SetUnsafe();
        }

        /* Update estimator */
        Offboard::MocapStateEstimator::MocapEstimatedState estState = est->GetPrediction(systemLatencyTime);
        safetyNet.UpdateWithEstimator(estState, est->GetTimeSinceLastGoodMeasurement());

        /* Publish estimator output */
        hiperlab_rostools::estimator_output estOutMsg;
        estOutMsg.header.stamp = ros::Time::now();
        estOutMsg.vehicleID = est->GetID();
        estOutMsg.posx = estState.pos.x;
        estOutMsg.posy = estState.pos.y;
        estOutMsg.posz = estState.pos.z;
        estOutMsg.velx = estState.vel.x;
        estOutMsg.vely = estState.vel.y;
        estOutMsg.velz = estState.vel.z;
        estOutMsg.attq0 = estState.att[0];
        estOutMsg.attq1 = estState.att[1];
        estOutMsg.attq2 = estState.att[2];
        estOutMsg.attq3 = estState.att[3];
        estOutMsg.attyaw = estState.att.ToEulerYPR().x;
        estOutMsg.attpitch = estState.att.ToEulerYPR().y;
        estOutMsg.attroll = estState.att.ToEulerYPR().z;
        estOutMsg.angvelx = estState.angVel.x;
        estOutMsg.angvely = estState.angVel.y;
        estOutMsg.angvelz = estState.angVel.z;
        pubEstimate.publish(estOutMsg);

        /* Update controller */
        if (!safetyNet.GetIsSafe())
        {
            flightStage = StageEmergency;
        }
        bool stageChange = flightStage != lastFlightStage;
        lastFlightStage = flightStage;
        if (stageChange)
        {
            stageTimer.Reset();
        }
        hiperlab_rostools::radio_command cmdMsg;
        uint8_t rawMsg[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
        switch (flightStage)
        {
        case StageWaitForStart:
            if (stageChange)
            {
                cout << "Waiting for start signal.\n";
            }
            if (shouldStart)
            {
                flightStage = StageSpoolUp;
            }
            break;

        case StageSpoolUp:
            if (stageChange)
            {
                cout << "Spooling up motors.\n";
            }
            {
                /* Vehicle will not move, so set predicted values to zero */
                est->SetPredictedValues(Vec3d(0, 0, 0), Vec3d(0, 0, 0));
                /* Set motor speeds */
                const double motorSpoolUpTime = 1.0; //[s]
                const double spoolUpSpeed = 200;     //[rad/s]
                float desMotorSpeeds[4] = {spoolUpSpeed, spoolUpSpeed, spoolUpSpeed, spoolUpSpeed};
                RadioTypes::RadioMessageDecoded::CreateSpeedsCommand(0, desMotorSpeeds, rawMsg);
                for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++)
                {
                    cmdMsg.raw[i] = rawMsg[i];
                }
                /* Wait for motors to spool up */
                if (stageTimer.GetSeconds<double>() > motorSpoolUpTime)
                {
                    flightStage = StageTakeoff;
                }
            }
            break;

        case StageTakeoff:
            if (stageChange)
            {
                cout << "Taking off.\n";
                initPos = estState.pos;
            }
            {
                double const takeOffTime = 3.0; //[s]
                double frac = stageTimer.GetSeconds<double>() / takeOffTime;
                if (frac >= 1.0)
                {
                    flightStage = StageFlight;
                    frac = 1.0;
                }
                Vec3d cmdPos = (1 - frac) * initPos + frac * desPos;
                cmdMsg = RunCtrl(estState, cmdPos, Vec3d(0, 0, 0), Vec3d(0, 0, 0), desYaw);
            }
            break;

        case StageFlight:
            if (stageChange)
            {
                cout << "Entering flight stage.\n";
                cout << "Press Blue to start Y-Flight.\n";
                cout << "Press Yellow to start 3D-Flight.\n";
            }
            cmdMsg = RunCtrl(estState, desPos, Vec3d(0, 0, 0), Vec3d(0, 0, 0), desYaw);

            if (shouldStop)
            {
                flightStage = StageLanding;
            }
            if (shouldYFlight)
            {
                flightStage = StageYFlight;
            }
            if (should3DFlight)
            {
                flightStage = Stage3DFlight;
            }
            break;

        case StageYFlight:
            if (stageChange)
            {
                cout << "Entering y-flight stage.\n";
            }
            {
                double const circleTime = 6.0; //[s]
                double const circleRadius = 2.0; //[m]
                double const numCircles = 5.0; //[-]
                double frac = stageTimer.GetSeconds<double>() / circleTime;
                if (frac >= numCircles)
                {
                    flightStage = StageFlight;
                    frac = numCircles;
                }
                Vec3d cmdPos = Vec3d(0, circleRadius * sin(frac*2*M_PI), desPos.z);
                Vec3d cmdVel = Vec3d(0, circleRadius * 2 * M_PI / circleTime * cos(frac*2*M_PI), 0);
                cmdMsg = RunCtrl(estState, cmdPos, cmdVel, Vec3d(0, 0, 0), desYaw);
            }
            if (shouldStop)
            {
                flightStage = StageLanding;
            }
            break;

        // case StageZFlight:
        //     if (stageChange)
        //     {
        //         cout << "Entering z-flight stage.\n";
        //     }
        //     {
        //         double const circleTime = 4.0; //[s]
        //         double const circleRadius = 1.0; //[m]
        //         double const numCircles = 5.0; //[-]
        //         double frac = stageTimer.GetSeconds<double>() / circleTime;
        //         if (frac >= numCircles)
        //         {
        //             flightStage = StageFlight;
        //             frac = numCircles;
        //         }
        //         Vec3d cmdPos = Vec3d(0, 0, desPos.z + circleRadius * sin(frac*2*M_PI));
        //         Vec3d cmdVel = Vec3d(0, 0, circleRadius * 2 * M_PI / circleTime * cos(frac*2*M_PI));
        //         cmdMsg = RunCtrl(estState, cmdPos, cmdVel, Vec3d(0, 0, 0), desYaw);
        //     }
        //     if (shouldStop)
        //     {
        //         flightStage = StageLanding;
        //     }
        //     break;


        case Stage3DFlight:
            if (stageChange)
            {
                cout << "Entering 3D-flight stage.\n";
            }
            {
                double const circleTime = 5.0; //[s]
                double const circleRadius = 1.0; //[m]
                double const numCircles = 6.0; //[-]
                double const vertDist = 0.5;
                double const xOffset = -0.5;
                double frac = stageTimer.GetSeconds<double>() / circleTime;
                if (frac >= numCircles)
                {
                    flightStage = StageFlight;
                    frac = numCircles;
                }
                if (frac <= numCircles/2)
                {
                    Vec3d cmdPos = Vec3d(circleRadius*cos(frac*2*M_PI) + xOffset, 
                                         circleRadius*sin(frac*2*M_PI), 
                                         desPos.z+frac*vertDist);
                    Vec3d cmdVel = Vec3d(-circleRadius*2*M_PI/circleTime*sin(frac*2*M_PI), 
                                         circleRadius*2*M_PI/circleTime*cos(frac*2*M_PI), 
                                         vertDist/circleTime);
                    cmdMsg = RunCtrl(estState, cmdPos, cmdVel, Vec3d(0, 0, 0), desYaw);
                }
                else
                {
                    Vec3d cmdPos = Vec3d(circleRadius*cos(frac*2*M_PI) + xOffset,
                                         circleRadius*sin(frac*2*M_PI), 
                                         desPos.z+(numCircles-frac)*vertDist);
                    Vec3d cmdVel = Vec3d(-circleRadius*2*M_PI/circleTime*sin(frac*2*M_PI), 
                                         circleRadius*2*M_PI/circleTime*cos(frac*2*M_PI), 
                                         -vertDist/circleTime);
                    cmdMsg = RunCtrl(estState, cmdPos, cmdVel, Vec3d(0, 0, 0), desYaw);
                }
            }
            if (shouldStop)
            {
                flightStage = StageLanding;
            }
            break;


        case StageLanding:
            if (stageChange)
            {
                cout << "Starting landing.\n";
                initPos = estState.pos;
            }
            {
                // double const LANDING_SPEED = 0.25; // m/s
                double const landTime = 3.0;
                double frac = stageTimer.GetSeconds<double>() / landTime;
                Vec3d landPos = Vec3d(-0.5, 0, 0.6);
                if (frac >= 1.0)
                {
                    flightStage = StageComplete;
                    frac = 1.0;
                }
                Vec3d cmdPos = (1 - frac) * initPos + frac * landPos;
                cmdMsg = RunCtrl(estState, cmdPos, Vec3d(0, 0, 0), Vec3d(0, 0, 0), desYaw);
                
                // Vec3d cmdPos = desPos + stageTimer.GetSeconds<double>() * Vec3d(0, 0, -LANDING_SPEED);
                // if (cmdPos.z < 0)
                // {
                //     flightStage = StageComplete;
                // }
                // cmdMsg = RunCtrl(estState, cmdPos, Vec3d(0, 0, -LANDING_SPEED), Vec3d(0, 0, 0), desYaw);
            }
            break;

        case StageComplete:
            if (stageChange)
            {
                cout << "Landing complete. Idling.\n";
            }

            {
                est->SetPredictedValues(Vec3d(0, 0, 0), Vec3d(0, 0, 0));
                RadioTypes::RadioMessageDecoded::CreateIdleCommand(0, rawMsg);
                for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++)
                {
                    cmdMsg.raw[i] = rawMsg[i];
                }
            }

            if (stageTimer.GetSeconds<double>() > 1.0)
            {
                cout << "Exiting.\n";
                vehicleIsReadyForProgramToExit = true;
            }
            break;

        default:
        case StageEmergency:
            if (stageChange)
            {
                cout << "Emergency stage! Safety net = <"
                     << safetyNet.GetStatusString() << ">.\n";
            }
            {
                RadioTypes::RadioMessageDecoded::CreateKillCommand(0, rawMsg);
                for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++)
                {
                    cmdMsg.raw[i] = rawMsg[i];
                }
            }
            break;
        }
        cmdMsg.header.stamp = ros::Time::now();
        pubCmd.publish(cmdMsg);

        /* Check if vehicle is ready to exit */
        if (vehicleIsReadyForProgramToExit)
        {
            break;
        }
    }

    /* Exit */
    ros::shutdown();
    return 0;
}
