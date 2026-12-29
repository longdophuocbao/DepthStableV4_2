#pragma once
#include <stdint.h>
#define SOIL_HEIGHT_MIN_MM 0.0f
#define SOIL_HEIGHT_MAX_MM 50.0f
#define SOIL_HEIGHT_DEFAULT_MM 40.0f
#define SOIL_SETTING_HEAD2 0x5A
// Identical end-to-end frame: AA 5A, float height_mm, float sequence, payload XOR.
// Sequence zero reports the saved value at boot; commands require 1..60000.
struct __attribute__((__packed__)) SoilSetting {
  uint8_t head1, head2;
  float values[2];
  uint8_t checksum;
};
static_assert(sizeof(SoilSetting) == 11, "soil setting wire layout");
inline bool soilValuesValid(float height, float sequence) {
  return height >= SOIL_HEIGHT_MIN_MM && height <= SOIL_HEIGHT_MAX_MM &&
    sequence >= 0 && sequence <= 60000 && sequence == static_cast<uint32_t>(sequence);
}
