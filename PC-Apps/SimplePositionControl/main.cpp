/* A simple control program for a single quadcopter, using the mocap.
 *
 * TODO: Network data in, network data out...
 */

#include "Common/Time/HardwareTimer.hpp"
#include "Components/Offboard/MocapStateEstimator.hpp"
#include "Components/Offboard/QuadcopterController.hpp"

#include <fstream>
#include <iostream>
#include <thread>

using namespace std;

using namespace Offboard;

int main(void) {
  return 0;
#if 0
  //Set everything up.
  HardwareTimer timer;

  MocapStateEstimator est(&timer, 1);
  QuadcopterController ctrl;

  double const mainLoopFrequency = 50; //Hz

  Vec3d desiredPosition(0,0,2.0);

  Timer loopTimer(&timer);
  loopTimer.Reset();

  cout << "Waiting for estimator initialization...\n";
  for(;;){
    if(!est.GetIsInitialized()){
      //don't try to run a controller without a proper estimate!
      continue;
    }
  }
  cout << "Estimator initialized, continuing.\n";

  for(;;){
    double const sleepTime = 1.0/mainLoopFrequency - loopTimer.GetSeconds<double>();
    if(sleepTime <= 0){
      cout << "Main loop too slow: sleep time = " << sleepTime << "\n";
    }
    else{
      std::this_thread::sleep_for(std::chrono::milliseconds(int(1000*sleepTime)));
    }
    loopTimer.Reset();

    Vec3d const predAcc(0,0,0);
    Vec3d const predAngVel(0,0,0);
    est.Predict(predAcc, predAngVel);

    Vec3d cmdAngVel;
    double cmdThrust;
    ctrl.Run(est.GetPosition(),
             est.GetVelocity(),
             est.GetAttitude(),
             desiredPosition,
             Vec3d(0,0,0),
             Vec3d(0,0,0),
             cmdAngVel,
             cmdThrust);

    //todo: transmit the commanded thrust, angular velocity
  }
#endif
}


