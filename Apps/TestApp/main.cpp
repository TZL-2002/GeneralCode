#include <Common/Math/HAMatrix.hpp>
#include <Common/Math/Rotation.hpp>
#include <Common/Time/Timer.hpp>
#include <iostream>
#include <thread>

void TestTiming(void){
	Timer t;
	int sleepTime = 1;
	printf("Will sleep for %d seconds\n", sleepTime);
    std::this_thread::sleep_for (std::chrono::seconds(sleepTime));
	printf("\tMeasured duration %lfs, or %dus", t.GetSeconds<float>(), int(t.GetMicroSeconds()));
}

template<typename Real>
void TestRotations(void){
	Rotation<Real> rot = Rotation<Real>::FromRotationVector(Vec3<Real>(1,2,3));
	Vec3<Real> v(3,4,5);

	Vec3<Real> out = rot*v;
	printf("%f, %f, %f\n", out.x, out.y, out.z);
	printf("length  %f, %f\n", v.GetNorm2(), out.GetNorm2());
	return;
}

int main()
{
//	TestTiming();

	TestRotations<float>();
	TestRotations<double>();

	return 0;
}
