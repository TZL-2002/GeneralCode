#pragma once

#include "Common/Math/Vec3.hpp"

//Definitions for use with the radio

/* Assume that we transmit as follows:
 *
 * First byte  = message type
 * second byte = generic bits
 * third byte  = first "data" value
 * etc.
 */

namespace RadioTypes {

enum Type {
  invalid = 0,
  emergencyKillAll = 1,
  remoteControlAttitude = 2,
  positionCommand = 3,
  externalRatesCmd = 4,
};

struct RadioMessageDecoded {
 public:
  enum {
    IDX_TYPE = 0,
    IDX_TARGET_ID = IDX_TYPE + 1,
    IDX_FLAGS = IDX_TARGET_ID + 1,
    IDX_FLOATS = IDX_FLAGS + 1,
    NUM_RADIO_DATA_FIELDS = 4,
  };

  enum {
    MAX_VAL_CMD_THRUST = 30,
    MAX_VAL_CMD_ANG_RATES = 30,
    MAX_VAL_POS_CMD = 10,
  };

  static uint8_t encodeToRadioByte(float const valIn, float const limit) {
    int out = (valIn * 128 / limit) + 128;
    if (out < 0) {
      return 0;
    } else if (out > 255) {
      return 255;
    }
    return uint8_t(out);
  }

  static float decodeFromRadioByte(uint8_t const byteIn, float const limit) {
    return limit * (byteIn - 128) / 128.0f;
  }

  RadioMessageDecoded() {
    type = invalid;
    flags = 0;
    targetId = 0;
  }

  static inline void CreateRawDataPositionCommand(uint8_t const targetId,
                                                  uint8_t const flags,
                                                  Vec3f const desPos,
                                                  uint8_t rawOut[32]) {
    rawOut[IDX_TYPE] = positionCommand;
    rawOut[IDX_TARGET_ID] = targetId;
    rawOut[IDX_FLAGS] = flags;
    for (int i = 0; i < 3; i++) {
      rawOut[IDX_FLOATS + i] = encodeToRadioByte(desPos[i], MAX_VAL_POS_CMD);
    }
  }

  static inline void CreateRawLowLevelCommand(uint8_t const targetId,
                                                  uint8_t const flags,
                                                  float const desTotalThrust,
                                                  Vec3f const desAngVel,
                                                  uint8_t rawOut[32]) {
    rawOut[IDX_TYPE] = positionCommand;
    rawOut[IDX_TARGET_ID] = targetId;
    rawOut[IDX_FLAGS] = flags;
    rawOut[IDX_FLOATS] = encodeToRadioByte(desTotalThrust, MAX_VAL_CMD_THRUST);
    for (int i = 0; i < 3; i++) {
      rawOut[IDX_FLOATS + i + 1] = encodeToRadioByte(desAngVel[i], MAX_VAL_CMD_ANG_RATES);
    }
  }

  inline RadioMessageDecoded(uint8_t const raw[32]) {
    type = raw[IDX_TYPE];
    targetId = raw[IDX_TARGET_ID];
    flags = raw[IDX_FLAGS];

    //scale message:
    switch (type) {
      case positionCommand:
        for (int i = 0; i < NUM_RADIO_DATA_FIELDS; i++) {
          floats[i] = decodeFromRadioByte(raw[IDX_FLOATS + i], MAX_VAL_POS_CMD);
        }
        break;

      case externalRatesCmd:
        floats[0] = decodeFromRadioByte(raw[IDX_FLOATS + 0],
                                        MAX_VAL_CMD_THRUST);
        for (int i = 1; i < NUM_RADIO_DATA_FIELDS; i++) {
          floats[i] = decodeFromRadioByte(raw[IDX_FLOATS + i],
                                          MAX_VAL_CMD_ANG_RATES);
        }
        break;

      case remoteControlAttitude:
      default:  //if you're sending some other type of radio command
        for (int i = 0; i < NUM_RADIO_DATA_FIELDS; i++) {
          floats[i] = decodeFromRadioByte(raw[IDX_FLOATS + i], 1.0);
        }
        break;

    }
  }

  uint8_t type;
  uint8_t targetId;
  uint8_t flags;
  float floats[NUM_RADIO_DATA_FIELDS];
 private:
};

}

