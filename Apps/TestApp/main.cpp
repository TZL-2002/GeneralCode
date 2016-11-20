#include "Common/Time/Timer.h"
#include "Common/Math/Rotationd.h"
#include "Common/Math/HAMatrix.h"

#include <iostream>
#include <thread>

void TestTiming(void){
	Timer t;
	int sleepTime = 1;
	printf("Will sleep for %d seconds\n", sleepTime);
    std::this_thread::sleep_for (std::chrono::seconds(sleepTime));
	printf("\tMeasured duration %lfs, or %dus", t.GetSeconds<float>(), int(t.GetMicroSeconds()));
}

int main()
{
	TestTiming();

	return 0;
}
