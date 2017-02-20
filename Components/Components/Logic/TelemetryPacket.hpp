/* Telemetry packet header file
 * Author: Eugene Lo
 */
#pragma once

#include <stdlib.h>
#define TELEMETRY_RANGE_LOWER -30
#define TELEMETRY_RANGE_UPPER 30


typedef struct {
  // Header Info
  uint8_t ID;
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
  uint8_t ID;
  uint8_t seqNum;
  float accel[3];
  float gyro[3];
  double position[3];
  double velocity[3];
  double attitude[3];
} original_data_t;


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

/* Decode an entire telemetry_packet */
inline original_data_t decode_packet(telemetry_packet_t *tel) {
  original_data_t orig;
  orig.ID = tel->ID;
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

 