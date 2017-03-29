/**
 * Example for how to send arbitrary floats out from the Crazyflie on-board radio
 * Corresponding receiving application: receive_from_cf
 *
 * @author Eugene Lo
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <px4_config.h>
#include <px4_tasks.h>
#include <px4_posix.h>

#include <uORB/uORB.h>
#include <uORB/topics/radio_send.h>
#include <uORB/topics/radio_send_ready.h>

#include "Common/DataTypes/TelemetryPacket.hpp"

extern "C" __EXPORT int send_floats_main(int argc, char *argv[]);

const unsigned SENDING_FREQUENCY = 500; // Hz
static struct radio_send_ready_s rsReady;
static int orb_sub_radioSendReady;
static struct radio_send_s radio_send;
static orb_advert_t orb_pub_radioSend;
static bool ready;

static void usage() {
  printf("usage: send_floats <a> <b> <f0> <f1> <f2> ...\n");
  printf("\t\ta: minimum range of input\n");
  printf("\t\tb: maximum range of input\n");
  printf("\t\tfi: float to send\n");
  printf("\n");
  printf("\tCan only send up to 14 floats at a time.\n");
  printf("\n");
  return;
}


int send_floats_main(int argc, char *argv[]) {
  if (argc < 4 or argc > 14 or strcmp(argv[1], "usage") == 0) {
    usage();
    return -1;
  }

  printf("Argc: %d\n", argc);
  for (int i = 0; i < argc; i++) {
    printf("Argv %d: %s\n", i, argv[i]);
  }
  printf("\n");

  /* Process user inputs */
  // TODO: Validate user input
  // Grab ranges
  double a = atof(argv[1]);
  double b = atof(argv[2]);
  // Grab data
  float inputs[argc-2];
  for (int i = 0; i < argc - 2; i++) {
    inputs[i] = atof(argv[i+3]);
  }


  /* TelemetryPacket setup */
  /*mwm broken
  float_packet_t packet = {};
  float_packet_t *floatPacket = &packet;
  // Convert inputs [-1,1] range
  for (int i = 0; i < argc-2; i++) {
    inputs[i] = MapToOnesRange(inputs[i], a, b);
  }
  // Create floatPacket
  EncodeFloatPacket(floatPacket, inputs, argc-2);
  */


  /* UORB Stuff */
  // Setup
  if (!orb_pub_radioSend) {
    memset(&radio_send, 0, sizeof(radio_send));
    orb_pub_radioSend = orb_advertise(ORB_ID(radio_send), &radio_send);
  }
  
  if (!orb_sub_radioSendReady) {
    orb_sub_radioSendReady = orb_subscribe(ORB_ID(radio_send_ready));
  }

  if (!ready) {
    memset(&rsReady, 0, sizeof(rsReady));
    orb_copy(ORB_ID(radio_send_ready), orb_sub_radioSendReady, &rsReady);
    ready = rsReady.is_ready;
  }

  bool updated;

  // Prepare radio_send packet
  /*mwm broken
  radio_send.numPackets = 1;
  memset(radio_send.data1, 0, sizeof(radio_send.data1));
  memcpy(radio_send.data1, floatPacket, sizeof(float_packet_t));
  */

  // Publish to uorb when syslink is ready
  printf("Attempting to publish to radio_send uORB\n");
  while (true) {
    updated = false;
    orb_check(orb_sub_radioSendReady, &updated);
    if (updated) {
      memset(&rsReady, 0, sizeof(rsReady));
      orb_copy(ORB_ID(radio_send_ready), orb_sub_radioSendReady, &rsReady);
      ready = rsReady.is_ready;
      printf("Updated ready\n");
    }

    printf("ready: %d\n", ready);

    if (ready) {
      orb_publish(ORB_ID(radio_send), orb_pub_radioSend, &radio_send);
      printf("Publish success!\n");
      break;
    } else {
      printf("Syslink not ready.\n");
    }

    usleep(1/SENDING_FREQUENCY * 1e6);
  }

  return 0;
}
