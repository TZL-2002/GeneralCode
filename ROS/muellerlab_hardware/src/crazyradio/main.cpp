#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <poll.h>
#include <signal.h>

#include <memory>
#include <mutex>

#include "cfradio.h"

#include <ros/ros.h>
#include "muellerlab_rostools/radio_command.h"
#include "Common/DataTypes/RadioTypes.hpp"
#include "Common/DataTypes/TelemetryPacket.hpp"

using namespace TelemetryPacket;

static libusb_context *ctx;

static bool running;

static cfradio radio;
static_assert(RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE <= CRTP_MAX_DATA_SIZE, "Cannot have radio packets larger than CRTP_MAX_DATA_SIZE");

struct {
  crtp_message_t buf[1];  // Messages received from GCS which should be sent to usb
  bool volatile haveMsg;
} messageToBeTx;

using namespace std;

struct {
  mutex msgMutex;  //protect against concurrency problems
  uint8_t raw[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
  volatile bool isNew;
} latestRadioCmdMessage;

void callbackRadioCmd(const muellerlab_rostools::radio_command& msg) {

  std::lock_guard<std::mutex> guard(latestRadioCmdMessage.msgMutex);
  latestRadioCmdMessage.isNew = true;

  //todo: should be a nicer way to do this, using e.g. memcpy...
  for (int i = 0; i < RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE; i++) {
    latestRadioCmdMessage.raw[i] = msg.raw[i];
  }

  static bool printFirst = false;
  if (!printFirst) {
    printf("Received first radio command in callback\n");
    printFirst = true;
  }
}

void signal_sigint(int s) {
  running = false;
}

// Grabs a message from the client buffer if there are any
int fetch_message(crtp_message_t *buf) {
//  if (cfclient_buffer_empty (&client)) {
  if (!messageToBeTx.haveMsg) {
    return 0;
  }

  crtp_message_t *msg = messageToBeTx.buf;
  // TODO: This could be more efficient
  memcpy(buf, msg, sizeof(crtp_message_t));
  messageToBeTx.haveMsg = false;
  return 1;
}

int handle_message(int status, crtp_message_t *msg) {
  if (msg->port != CRTP_PORT_MAVLINK)
    return 0;

  static bool firstHandleMessage = true;
  if (firstHandleMessage) {
    firstHandleMessage = false;
    printf("Got firstHandleMessage!\n");
  }

  int bytes_received = msg->size;
#define BUFFER_SIZE 32//magic number!

  if (bytes_received < 0) {
    printf("recvfrom() failed\n");
    return 0;
  } else if (bytes_received == 0) {
    std::cout << "No bytes received.\n";
  } else {

    data_packet_t data = *((data_packet_t *) msg->data);
    if (data.type == telemetry_packet_type) {
      telemetryPacket src;
      DecodeTelemetryPacket(data, src);

      /* Do something of interest here. For now, just printing variable values. */

      printf("Type: %d\n", src.type);
      printf("ID: %d\n", src.id);
      printf("SeqNum: %d\n", src.seqNum);
      if (src.seqNum == 0) {
        printf("\tAccelerometer:\n");
        printf("\t\tacc   = (%.3f, %.3f, %.3f)m/s**2\n", src.accel[0],
               src.accel[1], src.accel[2]);
        printf("\tRate gyro:\n");
        printf("\t\tgyro  = (%.3f, %.3f, %.3f)rad/s\n", src.gyro[0],
               src.gyro[1], src.gyro[2]);
      } else if (src.seqNum == 1) {
        printf("\tEstimator:\n");
        printf("\t\tpos    = (%.3f, %.3f, %.3f)m\n", src.position[0],
               src.position[1], src.position[2]);
        printf("\t\tvel    = (%.3f, %.3f, %.3f)m/s\n", src.velocity[0],
               src.velocity[1], src.velocity[2]);
        printf("\t\tatt    = (%.3f, %.3f, %.3f)rad\n", src.attitude[0],
               src.attitude[1], src.attitude[2]);
        printf("\t\tpanicReason = %d\n", src.panicReason);
        printf("\n");

      }

    } else if (data.type == float_packet_type) {
      // Hardcoding number of packets as maximum number allowed (14)
      float floats[14];
      DecodeFloatPacket(data, floats, 14);

      /* Hardcoding limits on floats as a,b here. Depending on what data
       was originally sent, this may not be valid to do. */
      double a = -10;
      double b = 10;

      printf("Type: %d\n", data.type);
      printf("ID: %d\n", data.id);

      for (int i = 0; i < 14; i++) {
        printf("f%d: %.3f\n", i, MapToAB(floats[i], a, b));
      }
      printf("\n");
    }
  }

  // Forward to udp
  /*mwm: TODO: do something here...
   sendto(client.netfd, &msg->data, msg->size - 1, 0,
   (const sockaddr*) (&client.client_addr), sizeof(client.client_addr));
   */
  return 1;
}

#define MIN(X, Y) (((X) < (Y)) ? (X) : (Y))

int main(int argc, char *argv[]) {
  ////////////////////////////////////////////////////////////////
  //ROS setup
  ////////////////////////////////////////////////////////////////
  ros::init(argc, argv, "crazyradio");
  ros::NodeHandle n;
  ros::Subscriber subRadioCmd = n.subscribe("radio_command", 1000,
                                            callbackRadioCmd);

  ////////////////////////////////////////////////////////////////
  //USB setup
  ////////////////////////////////////////////////////////////////
  int res = 0;
  if (libusb_init(&ctx) != 0) {
    printf("Failed to init libusb\n");
    return 1;
  }

  //int cfradio_open(cfradio *radio, libusb_context *ctx, cfradio_fetcher fetcher, cfradio_handler handler) {
  if (cfradio_open(&radio, ctx, fetch_message, handle_message) != 0) {
    return 1;
  }

  struct pollfd fds[16];  // TODO: We won't need all of them, but I don't know how many libusb needs
  int nfds = 0;

  // First descriptor for udp socket
//  fds[0].fd = client.netfd;
//  fds[0].events = POLLIN;  // TODO: Set netfd to non-blocking and allow the OS to buffer the sendto if needed

  // Rest for usb
  const struct libusb_pollfd **usbfds = libusb_get_pollfds(ctx);
  for (int i = 0; usbfds[i] != NULL; i++) {
    fds[nfds].fd = usbfds[i]->fd;
    fds[nfds].events = usbfds[i]->events;
    nfds++;
  }
  //libusb_free_pollfds(usbfds);

  struct timeval tv;
  memset(&tv, 0, sizeof(tv));

  printf("Waiting for messages...\n");

  //Start ROS spinner:
  ros::AsyncSpinner spinner(0);
  spinner.start();

  while (ros::ok()) {
    res = poll(fds, nfds, 50);
    if (res < 0) {
      // Error
      continue;
    } else if (res == 0 && !latestRadioCmdMessage.isNew) {
      // timeout
      cfradio_notify(&radio);
      continue;
    }

    {
      std::lock_guard<std::mutex> guard(latestRadioCmdMessage.msgMutex);
      if (latestRadioCmdMessage.isNew) {
        latestRadioCmdMessage.isNew = false;

//        int res = recvfrom(client.netfd, buf, 512, 0, NULL, NULL);
        int size = MIN(CRTP_MAX_DATA_SIZE,
                       RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE);

        crtp_message_t *msg = messageToBeTx.buf;
        msg->size = size + 1;
        msg->header = 0;
        msg->port = CRTP_PORT_MAVLINK;
        memcpy(msg->data, latestRadioCmdMessage.raw, size);

        static bool firstRosMsg = true;
        if (firstRosMsg) {
          firstRosMsg = false;
          printf("ROS msg size = %d:\n", msg->size);
          for (int i = 0; i < size; i++) {
            printf("%02d,", int(msg->data[i]));
          }
          printf("\n");
        }

        messageToBeTx.haveMsg = true;

        cfradio_notify(&radio);
      }
    }

    // The rest must be usb fds
    if (res > 0) {
      static bool firstTelemetryMsg = true;
      if (firstTelemetryMsg) {
        firstTelemetryMsg = false;
        printf("Got a telemetry!\n");
      }
      libusb_handle_events_timeout_completed(ctx, &tv, NULL);
    }
  }

  printf("Releasing...\n");

  cfradio_close(&radio);

//	libusb_exit(ctx);
  printf("Done!\n");
}
