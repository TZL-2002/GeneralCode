#pragma once

//Definitions for use with the radio

/* Assume that we transmit as follows:
 *
 * First byte  = message type
 * second byte = generic bits
 * third byte  = first "data" value
 * etc.
 */

namespace RadioTypes {

enum {
  IDX_TYPE = 0,
  IDX_TARGET_ID = IDX_TYPE +1,
  IDX_FLAGS = IDX_TARGET_ID + 1,
  IDX_FLOATS = IDX_FLAGS + 1,
  NUM_RADIO_DATA_FIELDS = 4,
};

enum Type{
  invalid = 0,
  emergencyKillAll = 1,
  remoteControlAttitude = 2,
  positionCommand = 3,
  externalRatesCmd = 4,
};

struct RadioMessageDecoded {
 public:
  enum RadioMsgScales {
    RADIO_POS_MSG_SCALE = 5,
  };

  RadioMessageDecoded() {
    type = invalid;
    flags = 0;
  }

  inline RadioMessageDecoded(uint8_t const raw[32]) {
    type = raw[IDX_TYPE];
    targetId = raw[IDX_TARGET_ID];
    flags = raw[IDX_FLAGS];
    for (int i = 0; i < NUM_RADIO_DATA_FIELDS; i++) {
      floats[i] = convertRadioFieldToFloat(raw[IDX_FLOATS + i]);
    }
  }

  uint8_t type;
  uint8_t targetId;
  uint8_t flags;
  float floats[NUM_RADIO_DATA_FIELDS];
 private:
  inline float convertRadioFieldToFloat(uint8_t const in) {
    return (in - 128) / 128.0f;
  }
};

}

