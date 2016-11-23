/* Quadcopter app
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <px4_config.h>
#include <px4_tasks.h>
#include <px4_posix.h>

#include <nuttx/sched.h>

#include <systemlib/systemlib.h>
#include <systemlib/perf_counter.h>
#include <systemlib/err.h>

#include <uORB/topics/actuator_direct.h>

struct actuator_direct_s actuatorCmds;
orb_advert_t actuatorCmds_pub_fd;

#include <uORB/uORB.h>

#include <pthread.h>

#include "Components/Logic/QuadcopterLogic.hpp"

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */

extern "C" __EXPORT int quad_main(int argc, char *argv[]);
void OnTimer(void* p);
int logicThread(int argc, char *argv[]);
int StartMainDaemon(void);
int StopMainDaemon();

const unsigned ONBOARD_FREQUENCY = 1000;

using namespace Onboard;

QuadcopterLogic logic;

void OnTimer(void* p)
{
	sem_t* _sem = (sem_t*) p;
	int svalue;
	sem_getvalue(_sem, &svalue);
	if (svalue < 0)
		sem_post(_sem);
}

static void usage()
{
	printf("usage:\n");
	printf("Normal operation: quad {start|stop|status}\n");
	printf("\n");
	return;
}

int logicThread(int argc, char *argv[])
{
	static struct hrt_call ol_tick_call;
	memset(&ol_tick_call, 0, sizeof(ol_tick_call));

	printf("Started: fast_loop...\n");

	sem_t _sem;
	sem_init(&_sem, 0, 0);

	const hrt_abstime updatePeriod = 1000000 / ONBOARD_FREQUENCY;
	hrt_call_every(&ol_tick_call, updatePeriod, updatePeriod, &OnTimer, &_sem);

	perf_counter_t perf_timer_obLogic;
	perf_timer_obLogic = perf_alloc(PC_ELAPSED, "quad_logic_run");

	while (thread_running)
	{
		sem_wait(&_sem);
		perf_begin(perf_timer_obLogic);

		//TODO: set inputs

		logic.Run();

        actuatorCmds.nvalues = 4;
		for(int i=0; i<4; i++)
		{
//			actuatorCmds.values[i] = logic.GetMotorSpeedCmd(i);
            actuatorCmds.values[i] = 100;
		}
        orb_publish(ORB_ID(actuator_direct), actuatorCmds_pub_fd, &actuatorCmds);

		//TODO outputs

		perf_end(perf_timer_obLogic);
	}

	hrt_cancel(&ol_tick_call);
	usleep(100);
	sem_destroy(&_sem);

	printf("Exiting: fast_loop\n");

	return 0;
}

int StartMainDaemon(void)
{
	if (thread_running)
	{
		printf("Thread already running\n");
		return 0;
	}

	usleep(100000);

	printf("Started\n");
	thread_running = true;

	daemon_task = px4_task_spawn_cmd("logic_quad", SCHED_DEFAULT,
	SCHED_PRIORITY_DEFAULT, 4096, logicThread, (char * const *) NULL);

	return 0;
}

int StopMainDaemon()
{
	if (!thread_running)
		return 0;
	thread_running = false;

	usleep(1000);
	OnTimer(nullptr);

	printf("done!\n");
	return 0;
}

int quad_main(int argc, char *argv[])
{
	static bool haveAdvertised = false;
	if(!haveAdvertised)
	{
		haveAdvertised = true;
		memset(&actuatorCmds, 0, sizeof(actuatorCmds));
		actuatorCmds_pub_fd = orb_advertise(ORB_ID(actuator_direct), &actuatorCmds);

	}

	if (argc < 1)
	{
		usage();
		return -1;
	}

	if (!strcmp(argv[1], "start"))
		return StartMainDaemon();
	if (!strcmp(argv[1], "stop"))
		return StopMainDaemon();

	if (!strcmp(argv[1], "test") || !strcmp(argv[1], "t"))
	{
		if (argc < 2)
		{
			usage();
			return -1;
		}

		//TODO: test modes
	}

	if (!strcmp(argv[1], "status"))
	{
		if (thread_running)
		{
			printf("\tquad is running.\n");
		}
		else
		{
			printf("\tquad not started\n");
		}
		return 0;
	}

	usage();
	return -1;
}
