/* Motor driver for crazyflie
 * Super non-portable!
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

#include <uORB/uORB.h>

#include <pthread.h>

#include "drivers/drv_pwm_output.h"

static volatile bool thread_running = false; /**< Daemon status flag */
static int daemon_task; /**< Handle of daemon task / thread */

extern "C" __EXPORT int cf_motors_main(int argc, char *argv[]);
void cf_motors_onTimer(void* p);
int motorsThread(int argc, char *argv[]);
int cf_motors_stopMainDaemon();

const unsigned LOOP_FREQUENCY = 1000;

void cf_motors_onTimer(void* p)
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
	printf("Normal operation: cf_motor {start|stop|status}\n");
	printf("\n");
	return;
}

int motorsThread(int argc, char *argv[])
{
	const uint32_t updatePeriod_us = 1000000 / LOOP_FREQUENCY;
	printf("sleep  = %d\n", int(updatePeriod_us));

	/* open for ioctl only */
	const char *dev = PWM_OUTPUT0_DEVICE_PATH;
	int fd = open(dev, 0);

	if (fd < 0) {
		printf("can't open %s, err = %d\n", dev, fd);
		return -1;
	}

    int ret1 = ioctl(fd, PWM_SERVO_SET_ARM_OK, 0);
    int ret2 = ioctl(fd, PWM_SERVO_ARM, 0);
	printf("Arming = %d, %d\n", ret1, ret2);

	int counter = 0;
	int pwm_value;
	if(argc>1)
	{
		//assume user is passing a PWM value
		pwm_value = atoi(argv[1]);
		printf("input = <%s> -> %d\n", argv[1], pwm_value);
	}
	else
	{
		pwm_value = 100;
	}

	while (thread_running)
	{
		counter++;
		if (counter > 1000)
		{
			thread_running = false;
		}

		for (int i = 0; i < 4; i++)
		{
			int ret = ioctl(fd, PWM_SERVO_SET(i), pwm_value);

			if (ret != OK)
			{
				err(1, "PWM_SERVO_SET(%d)", i);
			}
		}

		//TODO outputs

		usleep(updatePeriod_us);//TODO THis isn't very nice, there will be jitter between logic creating motor commands, and them beign executed.
	}

	//Make sure we exit with motors off:
    for (int i = 0; i < 4; i++)
    {
        int ret = ioctl(fd, PWM_SERVO_SET(i), 0);

        if (ret != OK)
        {
            err(1, "PWM_SERVO_SET(%d)", i);
        }
    }

    int ret = ioctl(fd, PWM_SERVO_DISARM, 0);
    printf("Disarmed PWM =%d\n", ret);

	printf("Exiting: fast_loop\n");

	return 0;
}

int cf_motors_stopMainDaemon()
{
	if (!thread_running)
		return 0;
	thread_running = false;

	usleep(1000);
	cf_motors_onTimer(nullptr);

	printf("done!\n");
	return 0;
}

int cf_motors_main(int argc, char *argv[])
{
	if (argc < 1)
	{
		usage();
		return -1;
	}

	if (!strcmp(argv[1], "start"))
	{
        if (thread_running)
        {
            printf("Thread already running\n");
            return 0;
        }

        usleep(100000);

        thread_running = true;

        daemon_task = px4_task_spawn_cmd("cf_motors", SCHED_DEFAULT,
            SCHED_PRIORITY_DEFAULT + 5, 2000, motorsThread,
                (argv) ? (char * const *) &argv[2] : (char * const *) NULL);

        printf("Started\n");
        return 0;
	}
	if (!strcmp(argv[1], "stop"))
		return cf_motors_stopMainDaemon();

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
			printf("\tmotors is running.\n");
		}
		else
		{
			printf("\tmotors not started\n");
		}
		return 0;
	}

	usage();
	return -1;
}
