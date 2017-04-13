#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <iostream>
#include <fstream>
#include <signal.h>

#include <sys/socket.h>
#include <netinet/ip.h>
#include <arpa/inet.h>

#include "Common/DataTypes/TelemetryPacket.hpp"

using namespace TelemetryPacket;

#define BUFFER_SIZE 32
#define SERVER "127.0.0.1"
#define PORT 14550
static int sd;
static std::ofstream myfile;

void my_handler(int s){
    printf("Caught signal %d\n",s);
    printf("Exiting program\n");
    close(sd);
    myfile.close();
    exit(0);
}

int main() {
    // Set up signal handler
    struct sigaction sigIntHandler;

    sigIntHandler.sa_handler = my_handler;
    sigemptyset(&sigIntHandler.sa_mask);
    sigIntHandler.sa_flags = 0;

    sigaction(SIGINT, &sigIntHandler, NULL);


    // Set up UDP Connection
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

    // Write header line to position.csv
    myfile.open("position.csv");
    myfile << "x,y,z\n";

    // Poll UDP connection for incoming telemetry
    int bytes_received;
    uint8_t buffer[BUFFER_SIZE];

    std::cout << "Beginning polling\n" << std::flush;
    while (1) {
        bytes_received = recvfrom(sd, buffer, BUFFER_SIZE, 0, (struct sockaddr *) &client_addr, &client_length);
        if (bytes_received < 0) {
            printf("recvfrom() failed\n");
            close(sd);
            exit(1);
        } else if (bytes_received == 0) {
            std::cout << "No bytes received.\n";
        } else {

            data_packet_t data = *((data_packet_t *) buffer);
            if (data.type == telemetry_packet_type) {
                telemetryPacket src;
                DecodeTelemetryPacket(data, src);

                /* Do something of interest here. For now, just printing variable values. */

                printf("Type: %d\n", src.type);
                printf("ID: %d\n", src.id);
                printf("SeqNum: %d\n", src.seqNum);
                if (src.seqNum == 0) {
                    printf("\tAccelerometer:\n");
                    printf("\t\tacc   = (%.3f, %.3f, %.3f)m/s**2\n", src.accel[0], src.accel[1], src.accel[2]);
                    printf("\tRate gyro:\n");
                    printf("\t\tgyro  = (%.3f, %.3f, %.3f)rad/s\n", src.gyro[0], src.gyro[1], src.gyro[2]);
                } else if (src.seqNum == 1) {
                    printf("\tEstimator:\n");
                    printf("\t\tpos    = (%.3f, %.3f, %.3f)m\n", src.position[0], src.position[1], src.position[2]);
                    printf("\t\tvel    = (%.3f, %.3f, %.3f)m/s\n", src.velocity[0], src.velocity[1], src.velocity[2]);
                    printf("\t\tatt    = (%.3f, %.3f, %.3f)rad\n", src.attitude[0], src.attitude[1], src.attitude[2]);
                    printf("\t\tpanicReason = %d\n", src.panicReason);
                    printf("\n");

                    /* Write position data to csv */
                    myfile << src.position[0] << "," << src.position[1] << "," << src.position[2] << "\n";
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
    }
    return 0;
}

