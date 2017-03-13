#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <iostream>

#include <sys/socket.h>
#include <netinet/ip.h>
#include <arpa/inet.h>

#include "../../../Components/Components/Logic/TelemetryPacket.hpp"

using namespace std;

#define BUFFER_SIZE 32
#define SERVER "127.0.0.1"
#define PORT 14550

int main(int argc, char *argv[]) {
    int sd, bytes_received;

    sd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sd < 0) {
        fprintf(stderr, "Could not create socket.\n");
        exit(0);
    }

    struct sockaddr_in client_addr;
    memset((char *)&client_addr, 0, sizeof(client_addr));
    client_addr.sin_family = AF_INET;
    client_addr.sin_port = htons(PORT);
    inet_pton(AF_INET, SERVER, &client_addr.sin_addr);
    socklen_t client_length = sizeof(client_addr);

    if (bind(sd, (struct sockaddr *) &client_addr, sizeof(client_addr)) < 0) {
        perror("bind failed");
        close(sd);
        return 1;
    }

    uint8_t buffer[BUFFER_SIZE];

    printf("Beginning polling\n");
    cout << flush;
    while (1) {
        bytes_received = recvfrom(sd, buffer, BUFFER_SIZE, 0, (struct sockaddr *) &client_addr, &client_length);
        if (bytes_received < 0) {
            printf("recvfrom() failed\n");
            close(sd);
            exit(1);
        }

        telemetry_packet_t *tel = (telemetry_packet_t *) buffer;
        if (tel->type == TELEMETRY_PACKET_TYPE) {
            original_data_t orig = DecodePacketFull(tel);

            printf("Type: %d\n", orig.type);
            printf("ID: %d\n", orig.ID);
            printf("SeqNum: %d\n", orig.seqNum);
            if (orig.seqNum == 1) {
                printf("\tAccelerometer:\n");
                printf("\t\tacc   = (%.3f, %.3f, %.3f)m/s**2\n", orig.accel[0], orig.accel[1], orig.accel[2]);
                printf("\tRate gyro:\n");
                printf("\t\tgyro  = (%.3f, %.3f, %.3f)rad/s\n", orig.gyro[0], orig.gyro[1], orig.gyro[2]);
            } else if  (orig.seqNum == 2) {
                printf("\tEstimator:\n");
                printf("\t\tpos    = (%.3f, %.3f, %.3f)m\n", orig.position[0], orig.position[1], orig.position[2]);
                printf("\t\tvel    = (%.3f, %.3f, %.3f)m/s\n", orig.velocity[0], orig.velocity[1], orig.velocity[2]);
                printf("\t\tatt    = (%.3f, %.3f, %.3f)rad\n", orig.attitude[0], orig.attitude[1], orig.attitude[2]);
                printf("\n");
            }
        } else if (tel->type == FLOAT_PACKET_TYPE) {
            float_packet_t *packet = (float_packet_t *) tel;
            double a = -10;
            double b = 10;

            printf("Type: %d\n", packet->type);
            printf("ID: %d\n", packet->ID);

            float data[14] = {};
            DecodeFloatPacket(packet, data);
            for (int i = 0; i < 14; i++) {
                printf("f%d: %.3f\n", i, MapToAB(data[i], a, b));
            }
            printf("\n");
        }
    }

    close(sd);
    return 0;
}

