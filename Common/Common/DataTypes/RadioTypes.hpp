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
  emergencyKillOne = 2,
  remoteControlAttitude = 3,
  positionCommand = 4,
  externalRatesCmd = 5,
};

struct RadioMessageDecoded {
 public:
  enum {
    IDX_TYPE = 0,
    IDX_TARGET_ID = IDX_TYPE + 1,
    IDX_FLAGS = IDX_TARGET_ID + 1,
    IDX_FLOATS = IDX_FLAGS + 1,
    RADIO_FLOAT_ENCODED_SIZE = 2,  //number of bytes we use to encode a float
    RADIO_FLOAT_ENCODED_MAX = 1 << (RADIO_FLOAT_ENCODED_SIZE * 8),
    RADIO_FLOAT_ENCODED_HALF = RADIO_FLOAT_ENCODED_MAX / 2,
    NUM_RADIO_FLOAT_FIELDS = 4,
    RAW_PACKET_SIZE = IDX_FLOATS
        + RADIO_FLOAT_ENCODED_SIZE * NUM_RADIO_FLOAT_FIELDS,
  };

  enum {
    MAX_VAL_CMD_THRUST = 15,
    MAX_VAL_CMD_ANG_RATES = 10,
    MAX_VAL_CMD_POS = 10,
    MAX_VAL_CMD_JOYSTICK = 1,
    MAX_VAL_DEFAULT = 1,
  };

  struct RawMessage{
    uint8_t raw[RadioTypes::RadioMessageDecoded::RAW_PACKET_SIZE];
  };

  static void encodeToRadioByte(float const valIn, float const limit,
                                unsigned const indx,
                                uint8_t bytes[RAW_PACKET_SIZE]) {
    int out = int(valIn * RADIO_FLOAT_ENCODED_HALF / limit + 0.5f)
        + RADIO_FLOAT_ENCODED_HALF;
    if (out < 0) {
      out = 0;
    } else if (out >= RADIO_FLOAT_ENCODED_MAX) {
      out = RADIO_FLOAT_ENCODED_MAX - 1;
    }

    //This is probably super non-portable, and a total hack...
    for (int i = 0; i < RADIO_FLOAT_ENCODED_SIZE; i++) {
      if (indx + i >= RAW_PACKET_SIZE) {
        //make sure we only write in allowed memory
        break;
      }
      bytes[indx + i] = (out >> ((RADIO_FLOAT_ENCODED_SIZE - i - 1) * 8)) % 256;  //the last 8 bits.
    }
    return;
  }

  static float decodeFromRadioBytes(uint8_t const bytesIn[RAW_PACKET_SIZE],
                                    unsigned const indx, float const limit) {
    int out = 0;
    //This is probably super non-portable, and a total hack...
    for (int i = 0; i < RADIO_FLOAT_ENCODED_SIZE; i++) {
      if (indx + i >= RAW_PACKET_SIZE) {
        //make sure we only write in allowed memory
        break;
      }
      out += bytesIn[indx + i] << ((RADIO_FLOAT_ENCODED_SIZE - 1 - i) * 8);
    }
    return limit * (out - RADIO_FLOAT_ENCODED_HALF)
        / float(RADIO_FLOAT_ENCODED_HALF);
  }

  RadioMessageDecoded() {
    type = invalid;
    flags = 0;
    targetId = 0;
  }

  static inline void CreateKillOneCommand(uint8_t const targetId,
                                          uint8_t const flags,
                                          uint8_t rawOut[RAW_PACKET_SIZE]) {
    rawOut[IDX_TYPE] = emergencyKillOne;
    rawOut[IDX_TARGET_ID] = targetId;
    rawOut[IDX_FLAGS] = flags;
  }

  static inline void CreateKillAllCommand(uint8_t const flags,
                                          uint8_t rawOut[RAW_PACKET_SIZE]) {
    rawOut[IDX_TYPE] = emergencyKillAll;
    rawOut[IDX_TARGET_ID] = 0;  //goes to all vehicles anyway
    rawOut[IDX_FLAGS] = flags;
  }

  static inline void CreatePositionCommand(uint8_t const targetId,
                                           uint8_t const flags,
                                           Vec3f const desPos,
                                           uint8_t rawOut[RAW_PACKET_SIZE]) {
    rawOut[IDX_TYPE] = positionCommand;
    rawOut[IDX_TARGET_ID] = targetId;
    rawOut[IDX_FLAGS] = flags;
    for (int i = 0; i < 3; i++) {
      encodeToRadioByte(desPos[i], MAX_VAL_CMD_POS,
                        IDX_FLOATS + i * RADIO_FLOAT_ENCODED_SIZE, rawOut);
    }
  }

  static inline void CreateLowLevelCommand(uint8_t const targetId,
                                           uint8_t const flags,
                                           float const desTotalThrust,
                                           Vec3f const desAngVel,
                                           uint8_t rawOut[RAW_PACKET_SIZE]) {
    rawOut[IDX_TYPE] = externalRatesCmd;
    rawOut[IDX_TARGET_ID] = targetId;
    rawOut[IDX_FLAGS] = flags;
    encodeToRadioByte(desTotalThrust, MAX_VAL_CMD_THRUST, IDX_FLOATS, rawOut);
    for (int i = 0; i < 3; i++) {
      encodeToRadioByte(desAngVel[i], MAX_VAL_CMD_ANG_RATES,
                        IDX_FLOATS + (i + 1) * RADIO_FLOAT_ENCODED_SIZE,
                        rawOut);
    }
  }

  static inline void CreateJoystickCommand(uint8_t const targetId,
                                           uint8_t const flags,
                                           float const jsThrust,
                                           float const jsYaw,
                                           float const jsPitch,
                                           float const jsRoll,
                                           uint8_t rawOut[RAW_PACKET_SIZE]) {
    rawOut[IDX_TYPE] = remoteControlAttitude;
    rawOut[IDX_TARGET_ID] = targetId;
    rawOut[IDX_FLAGS] = flags;
    encodeToRadioByte(jsThrust, MAX_VAL_CMD_JOYSTICK,
                      IDX_FLOATS + 0 * RADIO_FLOAT_ENCODED_SIZE, rawOut);
    encodeToRadioByte(jsYaw, MAX_VAL_CMD_JOYSTICK,
                      IDX_FLOATS + 1 * RADIO_FLOAT_ENCODED_SIZE, rawOut);
    encodeToRadioByte(jsPitch, MAX_VAL_CMD_JOYSTICK,
                      IDX_FLOATS + 2 * RADIO_FLOAT_ENCODED_SIZE, rawOut);
    encodeToRadioByte(jsRoll, MAX_VAL_CMD_JOYSTICK,
                      IDX_FLOATS + 3 * RADIO_FLOAT_ENCODED_SIZE, rawOut);
  }

  inline RadioMessageDecoded(uint8_t const raw[RAW_PACKET_SIZE]) {
    type = raw[IDX_TYPE];
    targetId = raw[IDX_TARGET_ID];
    flags = raw[IDX_FLAGS];

    //scale message:
    switch (type) {
      case positionCommand:
        for (int i = 0; i < NUM_RADIO_FLOAT_FIELDS; i++) {
          floats[i] = decodeFromRadioBytes(
              raw, IDX_FLOATS + i * RADIO_FLOAT_ENCODED_SIZE, MAX_VAL_CMD_POS);
        }
        break;

      case externalRatesCmd:
        floats[0] = decodeFromRadioBytes(
            raw, IDX_FLOATS + 0 * RADIO_FLOAT_ENCODED_SIZE, MAX_VAL_CMD_THRUST);
        for (int i = 1; i < NUM_RADIO_FLOAT_FIELDS; i++) {
          floats[i] = decodeFromRadioBytes(
              raw, IDX_FLOATS + i * RADIO_FLOAT_ENCODED_SIZE,
              MAX_VAL_CMD_ANG_RATES);
        }
        break;

      case remoteControlAttitude:
        for (int i = 0; i < NUM_RADIO_FLOAT_FIELDS; i++) {
          floats[i] = decodeFromRadioBytes(
              raw, IDX_FLOATS + i * RADIO_FLOAT_ENCODED_SIZE, MAX_VAL_CMD_JOYSTICK);
        }
        break;

      default:  //if you're sending some other type of radio command
        for (int i = 0; i < NUM_RADIO_FLOAT_FIELDS; i++) {
          floats[i] = decodeFromRadioBytes(
              raw, IDX_FLOATS + i * RADIO_FLOAT_ENCODED_SIZE, MAX_VAL_DEFAULT);
        }
        break;

    }
  }

  uint8_t type;
  uint8_t targetId;
  uint8_t flags;
  float floats[NUM_RADIO_FLOAT_FIELDS];
 private:
};

}

