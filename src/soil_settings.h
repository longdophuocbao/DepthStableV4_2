#pragma once
#include <stdint.h>
#define SOIL_HEIGHT_MIN_MM 0.0f
#define SOIL_HEIGHT_MAX_MM 50.0f
#define SOIL_HEIGHT_DEFAULT_MM 40.0f
inline bool validSoilHeight(float height) {
    return height >= SOIL_HEIGHT_MIN_MM && height <= SOIL_HEIGHT_MAX_MM;
}
