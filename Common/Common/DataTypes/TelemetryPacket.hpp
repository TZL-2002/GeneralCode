/* Telemetry packet header file
 * Author: Eugene Lo
 */
#pragma once

#include <stdlib.h>
#include <string.h>
#include <limits>

namespace TelemetryPacket {
/********************************
** GENERAL METHODS/DEFINITIONS **
********************************/
enum PacketType {
  telemetryPacketType = 0,
  floatPacketType = 1
};

struct data_packet_t { // Used for sending the packet to the radio
  uint8_t type;
  uint8_t id;
  uint16_t data[14];
}__attribute__((packed));


/* Map x from [a,b] to [-1,1] */
inline double MapToOnesRange(double x, double a, double b) {
  return ((x - a) / (b - a)) * 2 - 1;
}

/* Map x from [-1,1] to [a,b] */
inline double MapToAB(double x, double a, double b) {
  return ((x + 1) / 2) * (b - a) + a;
}

/* Encode values from range [-1,1] into 2 bytes.
   Input t is mapped to 0 iff t is outside of [-1,1].

   Maximum value of 2 byte uint is 2^16 - 1 = 65535.
   To encode a float from [-1,1], we scale the range up to
   [-2^15-1, 2^15-1] and then offset by +2^15 (since uints are non-negative).
   */
inline uint16_t EncodeOnesRange(float t) {
  uint16_t out;
  if (t < -1 || t > 1) {
    out = 0;
  } else {
    out = 32768 + 32767 * t;
  }
  return out;
}

/* Decode above encoding */
inline float DecodeOnesRange(uint16_t t) {
  if (t == 0) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return (t - 32768) / 32768.0;
}


/**********************
** TELEMETRY PACKETS **
**********************/
/* Range limits for packets used in QuadcopterLogic.cpp
   These limits are needed to perform the encoding/decoding from floats to ints
    (see MapToOnesRange, EncodeOnesRange above)
   Limits were determined empirically. */
const int TELEMETRY_RANGE_LOWER = -30;
const int TELEMETRY_RANGE_UPPER = 30;


struct telemetryPacket {
  // Header Info
  uint8_t type;
  uint8_t id; /* Defined for telemetryPackets as 2*count + seqNum.
  This works if there are at most 2 subtypes of telemetryPackets. If additional
  subtypes are to be introduced, this id scheme will need to be changed. */
  uint8_t seqNum; // Determines contents of packet, either 0 or 1
  /* seqNum = 0 -> packet includes accel, gyro */
  float accel[3];
  float gyro[3];
  /* seqNum = 1 -> packet includes position, attitude, velocity, panicReason */
  float position[3];
  float attitude[3];
  float velocity[3];
  uint8_t panicReason;
};


/* Encode a telemetryPacket into a data_packet_t */
inline void EncodeTelemetryPacket(telemetryPacket &src, data_packet_t &out) {
  out.type = src.type;
  out.id = src.id;
  uint8_t seqNum = src.id % 2;
  if (seqNum == 0) {
    for (int i = 0; i < 3; i++) {
      out.data[i] = EncodeOnesRange(MapToOnesRange(src.accel[i], TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER));
      out.data[i+3] = EncodeOnesRange(MapToOnesRange(src.gyro[i], TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER));
    }
  } else if (seqNum == 1) {
    for (int i = 0; i < 3; i++) {
      out.data[i] = EncodeOnesRange(MapToOnesRange(src.position[i], TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER));
      out.data[i+3] = EncodeOnesRange(MapToOnesRange(src.attitude[i], TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER));
      out.data[i+6] = EncodeOnesRange(MapToOnesRange(src.velocity[i], TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER));
    }
    memset(&out.data[10], (int) src.panicReason, 1);
  }
  return;
}

/* Decode a data_packet_t into a telemetryPacket */
inline void DecodeTelemetryPacket(data_packet_t &out, telemetryPacket &src) {
  src.type = out.type;
  src.id = out.id;
  src.seqNum = out.id % 2;
  if (src.seqNum == 0) {
    for (int i = 0; i < 3; i++) {
      src.accel[i] = MapToAB(DecodeOnesRange(out.data[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
      src.gyro[i] = MapToAB(DecodeOnesRange(out.data[i+3]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
    }
  } else if (src.seqNum == 1) {
    for (int i = 0; i < 3; i++) {
      src.position[i] = MapToAB(DecodeOnesRange(out.data[i]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
      src.velocity[i] = MapToAB(DecodeOnesRange(out.data[i+3]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
      src.attitude[i] = MapToAB(DecodeOnesRange(out.data[i+6]), TELEMETRY_RANGE_LOWER, TELEMETRY_RANGE_UPPER);
    }
    memcpy(&src.panicReason, &out.data[10], 1);
  }
  return;
}


/******************
** FLOAT PACKETS **
******************/
/* Reverts uints to floats in range [-1,1] */
inline void DecodeFloatPacket(data_packet_t &packet, float out[], int numFloats) {
  for (int i = 0; i < numFloats; i++) {
    if (i >= 14) break;
    out[i] = DecodeOnesRange(packet.data[i]);
  }
}

/* Assume floats in range [-1,1] */
inline void EncodeFloatPacket(data_packet_t &packet, float floats[], int numFloats) {
  packet.type = floatPacketType;

  int i;
  for (i = 0; i < numFloats; i++) {
    if (i >= 14) break;
    packet.data[i] = EncodeOnesRange(floats[i]);
  }

  for (; i < 14; i++) {
    packet.data[i] = EncodeOnesRange(0.0);
  }
}

}
