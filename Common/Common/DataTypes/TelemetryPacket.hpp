//Commenting out broken (mwm)
#if 0
TODOS:
1. Put everything in a namespace (here, probably "namespace TelemetryPacket")
2. Never use #defines in header files (you can use enums instead).
3. No magic numbers: if you use a number (e.g. 65535) the reader must know where it came from. Put a comment in.
4. This does not compile, so we need to fix that. First step: no complex unions, etc., in the logic. The logic should do logic stuff
     (such as encoding to the right range). We can leave the packing into a struct for the radio, that is fine. That will also make
     the code easier to read.
/* Telemetry packet header file
 * Author: Eugene Lo
 */
#pragma once

#include <stdlib.h>

/********************************
** GENERAL METHODS/DEFINITIONS **
********************************/
#define TELEMETRY_PACKET_TYPE 0
#define FLOAT_PACKET_TYPE 1

/* Map x from [a,b] to [-1,1] */
inline double MapToOnesRange(double x, double a, double b) {
  return ((x - a) / (b - a)) * 2 - 1;
}

/* Map x from [-1,1] to [a,b] */
inline double MapToAB(double x, double a, double b) {
  return ((x + 1) / 2) * (b - a) + a;
}

/* Encode values from range [-1,1] into 2 bytes */
template <typename T>
inline uint16_t EncodeOnesRange(T t) {
  uint16_t out = 32768 + 32768 * t;
  if (out < 0) out = 0;
  else if (out > 65535) out = 65535;
  return out;
}

/* Decode above encoding */
inline float DecodeOnesRange(uint16_t t) {
  return (t - 32768) / 32768.0;
}


/**********************
** TELEMETRY PACKETS **
**********************/
#define TELEMETRY_RANGE_LOWER -30
#define TELEMETRY_RANGE_UPPER 30


typedef struct {
  // Header Info
  uint8_t type;
  uint8_t id;
  uint8_t seqNum;
  union {
    struct { // Packet 1
      uint16_t accel[3];
      uint16_t gyro[3];
    };
    struct { // Packet 2
      uint16_t position[3];
      uint16_t attitude[3];
      uint16_t velocity[3];
    };
  };
}__attribute__((packed)) telemetry_packet_t;


typedef struct {
  uint8_t type;
  uint8_t id;
  uint8_t seqNum;
  float accel[3];
  float gyro[3];
  double position[3];
  double velocity[3];
  double attitude[3];
} original_data_t;


/* Decode an entire telemetry_packet */
inline original_data_t DecodePacketFull(telemetry_packet_t *tel) {
  original_data_t orig;
  orig.type = tel->type;
  orig.id = tel->id;
  orig.seqNum = tel->seqNum;
  for (int i = 0; i < 3; i++) {
    if (orig.seqNum == 1) {
      orig.accel[i] = MapToAB(DecodeOnesRange(tel->accel[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
      orig.gyro[i] = MapToAB(DecodeOnesRange(tel->gyro[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
    }
    else {
      orig.position[i] = MapToAB(DecodeOnesRange(tel->position[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
      orig.velocity[i] = MapToAB(DecodeOnesRange(tel->velocity[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
      orig.attitude[i] = MapToAB(DecodeOnesRange(tel->attitude[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
    }
  }
  return orig;
}


/*******************
** CUSTOM PACKETS **
*******************/

typedef struct {
  uint8_t type;
  uint8_t id; // optional
  uint16_t data[14];
}__attribute__((packed)) float_packet_t;


/* Assume floats in range [-1,1] */
inline void EncodeFloatPacket(float_packet_t* packet, float* floats, int numFloats) {
  packet->type = FLOAT_PACKET_TYPE;

  int i;
  for (i = 0; i < numFloats; i++) {
    if (i >= 14) break;
    packet->data[i] = EncodeOnesRange(floats[i]);
  }

  for (; i < 14; i++) {
    packet->data[i] = EncodeOnesRange(0.0);
  }
}

/* Reverts uints to floats in range [-1,1] */
inline float* DecodeFloatPacket(float_packet_t* packet, float* out) {
  for (int i = 0; i < 14; i++) {
    out[i] = DecodeOnesRange(packet->data[i]);
  }
  return out;
}


#endif
