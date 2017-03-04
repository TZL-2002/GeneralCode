/**
 * Example for how to send arbitrary floats out from the Crazyflie on-board radio
 * Corresponding receiving application: ________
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

#include "Components/Logic/TelemetryPacket.hpp"

extern "C" __EXPORT int send_floats_main(int argc, char *argv[]);

// UORB Stuff
static int orb_sub_radioReceived = 0;
static int orb_sub_radioSendReady = 0;

static void usage() {
  printf("usage: send_floats <a> <b> <f1> <f2> <f3> ...\n");
  printf("\t\ta: minimum range of input\n");
  printf("\t\tb: maximum range of input\n");
  printf("\t\tfi: float to send\n");
  printf("\n");
  printf("\tCan only send up to 14 floats at a time.\n");
  printf("\n");
  return;
}


int send_floats_main(int argc, char *argv[]) {
  if (argc < 4 or argc > 14) {
    usage();
    return -1;
  }

  /* Process user inputs */
  // TODO: Validate user input
  // Grab ranges
  double a = atof(argv[1]);
  double b = atof(argv[2]);
  // Grab floats to send
  float inputs[argc - 3];
  for (int i = 3; i < argc; i++) {
    inputs[i-3] = atof(argv[i]);
  }


  /* TelemetryPacket setup */
  float_packet_t packet = {};
  float_packet_t *floatPacket = &packet;
  // Convert inputs [-1,1] range
  for (int i = 0; i < argc-3; i++) {
    inputs[i] = MapToOnesRange(inputs[i], a, b);
  }
  // Convert to uints
  EncodeFloatPacket(inputs, floatPacket);


  /* UORB Stuff */
  // Setup
  struct radio_send_s radio_send;
  orb_advert_t radio_send_pub = orb_advertise(ORB_ID(radio_send), &radio_send);
  radio_send_ready_s rsReady;
  bool updated, sent;

  // Prepare radio_send packet
  radio_send.numPackets = 1;
  memset(radio_send.data1, 0, sizeof(radio_send.data1));
  memcpy(radio_send.data1, floatPacket, sizeof(float_packet_t));

  // Publish to uorb when syslink is ready
  sent = false;
  while (not sent) {
    updated = false;
    orb_check(orb_sub_radioSendReady, &updated);
    if (updated) {
      memset(&rsReady, 0, sizeof(rsReady));
      orb_copy(ORB_ID(radio_send_ready), orb_sub_radioSendReady, &rsReady);
      if (rsReady.is_ready) {
          sent |= orb_publish(ORB_ID(radio_send), radio_send_pub, &radio_send);
      }
    }
  }

  return 0;
}
