#pragma once

//Definitions for use with the radio

namespace RadioTypes {

enum {
  NUM_RADIO_FIELDS = 4,
};

inline float convertRadioFieldToFloat(uint8_t const in) {
  return (in - 128) / 128.0f;
}

}

