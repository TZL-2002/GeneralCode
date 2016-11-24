/****************************************************************************
 *
 *   Copyright (c) 2012-2016 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <px4_config.h>
#include <px4_tasks.h>
#include <px4_posix.h>

#include <nuttx/sched.h>

#include <systemlib/systemlib.h>
#include <systemlib/err.h>

#include <uORB/uORB.h>
#include <uORB/topics/ranging_report.h>

#include "P2PRanging.h"

extern "C" __EXPORT int ranging_main(int argc, char *argv[]);

static bool thread_should_exit = false;
static bool thread_running = false;
static bool thread_should_print_status = false;
static int daemon_task;

static uint8_t targetId = 0;

//UORB STUFF
struct ranging_report_s rangingReport;
orb_advert_t pub_fd_rangingReport = 0;

int ranging_thread_main(int argc, char *argv[]);

void usage();

void usage() {
  printf("UWB Ranging app, USAGE: range {start|stop|status}\n");
  printf("\t You need to start the app as follows:\n");
  printf("\t nsh> ranging start MY_ID VERBOSE [TARGETS]\n");
  printf("where:\n");
  printf("\t\tMY_ID is a positive integer, defining this unit's (unique) ID\n");
  printf("\t\tVERBOSE is either 0 or 1, defining whether to print the ranges to the screen\n");
  printf("\t\tTARGETS is an optional list of space-separated ranging target IDs\n");
  printf("\t\t  if no TARGETS are supplied, the unit will simply listen & respond.\n");
  printf("\t\t  NB: At most ONE unit may be configured with targets, for now.\n");
  printf("\n\nExample, for a listening unit, ID=1, not printing diagnostics:\n\tnsh> ranging start 1 0\n");
  printf("\n\nExample, for a range requesting unit, ID=2, ranging to IDs 1,3,4, and printing diagnostics:\n\tnsh> ranging start 2 1 1 3 4\n");

}

int ranging_main(int argc, char *argv[]) {
  if (argc <= 1) {
    usage();
    return 0;
  }

  if (!strcmp(argv[1], "stop")) {
    thread_should_exit = true;
    return 0;
  }

  if (!strcmp(argv[1], "status")) {
    if (thread_running) {
      thread_should_print_status = true;
    } else {
      warnx("\tnot started\n");
    }

    return 0;
  }

  if (!strcmp(argv[1], "targetOff")) {
    if (thread_running) {
      targetId = 0;
    } else {
      warnx("\tnot started\n");
    }

    return 0;
  }

  if (!strcmp(argv[1], "targetOn")) {
    if (thread_running) {
      targetId = 2;
    } else {
      warnx("\tnot started\n");
    }

    return 0;
  }

  if (!strcmp(argv[1], "start")) {

    if (thread_running) {
      warnx("daemon already running\n");
      /* this is not an error */
      return 0;
    }

    thread_should_exit = false;
    daemon_task = px4_task_spawn_cmd(
        "dw1000p2pranging", SCHED_DEFAULT,
        SCHED_PRIORITY_DEFAULT,
        2000, ranging_thread_main,
        (argv) ? (char * const *) &argv[2] : (char * const *) NULL);
    return 0;
  }

  usage();
  return -1;
}

int ranging_thread_main(int argc, char *argv[]) {
  //make sure the passed arguments make sense:
  //nsh> ranging start MY_ID VERBOSE [TARGETS]
  if(argc<3)
  {
    printf("Insufficient argument count = %d\n", argc);
    return -1;
  }

  uint8_t myId = uint8_t(atoi(argv[1]));
  bool verbose = !strcmp(argv[2], "1");

  if (!pub_fd_rangingReport) {
    memset(&rangingReport, 0, sizeof(rangingReport));
    pub_fd_rangingReport = orb_advertise(ORB_ID(ranging_report),
                                         &rangingReport);
    printf("Advertising uorb = %d\n", int(pub_fd_rangingReport));
  }

  printf("### P2P-ranging ###\n");
  if(verbose){
    printf("Verbose = true\n");
    printf("My ID = %d\n", int(myId));
  }

  static DW1000NS::P2PRanging p2pRanging;

  if (p2pRanging.Initialize(myId, 10)) {
    printf("Init failed, returning.");
    return -1;
  }

  for(int i=3; i<argc; i++){
    uint8_t target = uint8_t(atoi(argv[i]));
    printf("Adding target id = %d\n", int(target));
    if(p2pRanging.AddRangingTarget(target)==0){
      printf("Adding target id = %d\n", int(target));
    }
    else{
      printf("Coulnd't add ranging target id =%d!\n", int(target));
    }
  }

  thread_running = true;

  for (;;) {
    p2pRanging.runLoop();
    if (p2pRanging.HaveNewResult()) {
      p2pRanging.GetLatestResult(rangingReport.range,
                                 rangingReport.rangeTargetId,
                                 rangingReport.targetPos,
                                 rangingReport.targetCov);
      int res = orb_publish(ORB_ID(ranging_report), pub_fd_rangingReport,
                            &rangingReport);
      if (res < 0) {
        thread_running = false;
        printf("Error publishing to uorb = %d\n", res);
        continue;
      }
    }

    usleep(100);
    if (thread_should_exit) {
      break;
    }
    if (thread_should_print_status) {
      thread_should_print_status = false;
      p2pRanging.printStatus();
    }
  }
  thread_running = false;
  return 0;
}
