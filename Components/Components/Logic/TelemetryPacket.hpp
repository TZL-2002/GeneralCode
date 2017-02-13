/* Telemetry packet header file
 * Author: Eugene Lo
 */
#pragma once

#include <stdlib.h>


typedef struct {
  uint8_t ID;
  // uint8_t seq_num;
  uint16_t accel[3];
  uint16_t gyro[3];
  uint16_t position[3];
  uint16_t attitude[3];
  uint16_t velocity[3];
}__attribute__((packed)) telemetry_packet_t;


typedef struct {
  uint16_t ID;
  float accel[3];
  float gyro[3];
  double position[3];
  double velocity[3];
  double attitude[3];
} original_data_t;


/* Encode arbitrarily typed values into 2 bytes (16 bits) */
template <typename T>
inline uint16_t encode_val(T t) {
  uint16_t out = 32768 + 1000 * t;
  if (out < 0) out = 0;
  else if (out > 65535) out = 65535;
  return out;
}

inline int decode_int(uint16_t t) {
  return (t - 32768) / 1000;
}

/* Decode above encoding */
inline float decode_float(uint16_t t) {
  return (t - 32768) / 1000.0;
}

/* Decode an entire telemetry_packet */
inline original_data_t decode_packet(telemetry_packet_t *tel) {
  original_data_t orig;
  orig.ID = tel->ID;
  for (int i = 0; i < 3; i++) {
    orig.accel[i] = decode_float(tel->accel[i]);
    orig.gyro[i] = decode_float(tel->gyro[i]);
    orig.position[i] = (double) decode_float(tel->position[i]);
    orig.velocity[i] = (double) decode_float(tel->velocity[i]);
    orig.attitude[i] = (double) decode_float(tel->attitude[i]);
  }
  return orig;
}

 