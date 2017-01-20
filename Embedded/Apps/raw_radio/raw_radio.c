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

/**
 * @file raw_radio.c
 * Application for listening to raw data sent over crazyflie radio
 *
 * @author Eugene Lo
 */

#include <px4_config.h>
#include <px4_tasks.h>
#include <px4_posix.h>
#include <unistd.h>
#include <stdio.h>
#include <poll.h>
#include <string.h>

#include <uORB/uORB.h>
#include <uORB/topics/radio_received.h>
#include <uORB/topics/radio_send.h>

__EXPORT int raw_radio_main(int argc, char *argv[]);

unsigned numPackets = 0;

float decode_js_value(uint8_t const c);

float decode_js_value(uint8_t const c){
	return (c-128)/128.0f;
}

int raw_radio_main(int argc, char *argv[])
{
	PX4_INFO("I'm Alive!");

	/* subscribe to radio_received topic */
	int radio_received_fd = orb_subscribe(ORB_ID(radio_received));
	/* limit the update rate to 5 Hz */
	orb_set_interval(radio_received_fd, 200);

	px4_pollfd_struct_t fds[] = {
		{ .fd = radio_received_fd,   .events = POLLIN },
	};

	/* advertise radio_received_data topic */
	struct radio_send_s radio_send;
	memset(&radio_send, 0, sizeof(radio_send));
	orb_advert_t radio_send_pub = orb_advertise(ORB_ID(radio_send), &radio_send);


	int error_counter = 0;

	while (true) {
		/* wait for sensor update of 1 file descriptor for 1000 ms (1 second) */
		int poll_ret = px4_poll(fds, 1, 1000);

		/* handle the poll result */
		if (poll_ret == 0) {
			/* this means none of our providers is giving us data */
			// PX4_ERR("Got no data within a second\n");
			;

		} else if (poll_ret < 0) {
			/* this is seriously bad - should be an emergency */
			if (error_counter < 10 || error_counter % 50 == 0) {
				/* use a counter to prevent flooding (and slowing us down) */
				PX4_ERR("ERROR return value from poll(): %d", poll_ret);
			}

			error_counter++;

		} else {

			if (fds[0].revents & POLLIN) {
				/* obtained data for the first file descriptor */
				struct radio_received_s raw;
				memset(&raw, 0, sizeof(raw));
				/* copy sensors raw data into local buffer */
				orb_copy(ORB_ID(radio_received), radio_received_fd, &raw);
				char str[32];
				memset(&str, 0, sizeof(str));
				for (int j = 0; j < sizeof(raw.data); j++) {
					if (raw.data[j] > 0 && raw.data[j] < 128) {
						str[j] = raw.data[j];
					}
				}

				// Publish to radio_received uORB topic
				memcpy(radio_send.data, str, sizeof(radio_send.data));
				PX4_INFO("%s", radio_send.data);
				orb_publish(ORB_ID(radio_send), radio_send_pub, &radio_send);


				// PX4_INFO("%s\n", str);
				numPackets++;
				printf("Num packets = %d, ", (int)(numPackets));
				for (int j = 0; j < sizeof(raw.data); j++) {
					printf("%.3f,", (double) (decode_js_value(raw.data[j])));
				}
				printf("\n");
			}
		}
	}

	PX4_INFO("exiting");

	return 0;
}
