#pragma once

#include <cmath>
#include <driver/gpio.h>

#include "MT6816.h"
#include "config.h"

inline bool pitchTravelConfigured() {
    const float span = pitch_max_angle - pitch_min_angle;
    return std::isfinite(PITCH_STATIC_OFFSET) && std::isfinite(span) &&
           span < _2PI && pitch_end_stop_margin > 0.0f &&
           span > 2.0f * pitch_end_stop_margin;
}

inline void initializePitchEncoder(MT6816_custom& encoder) {
    SPI.begin(HALL_SENSOR_CLK_PIN, HALL_SENSOR_MISO_PIN, HALL_SENSOR_MOSI_PIN, HALL_SENSOR_CS_PIN);
    encoder.init(&SPI);
    gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_CLK_PIN), GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_MOSI_PIN), GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability(static_cast<gpio_num_t>(HALL_SENSOR_CS_PIN), GPIO_DRIVE_CAP_0);
}

inline float pitchAngle(MT6816_custom& encoder, int encoderSign) {
    if (encoder.hasError()) return NAN;
    // Choose the encoder's equivalent angle nearest the center of the travel arc.
    // This keeps the position continuous if the arc crosses the encoder's wrap.
    const float center = pitch_min_angle + (pitch_max_angle - pitch_min_angle) * 0.5f;
    const float relativeAngle = encoderSign * encoder.getMechanicalAngle() - PITCH_STATIC_OFFSET;
    return center + remainderf(relativeAngle - center, _2PI);
}

inline bool pitchWithinTravel(float angle) {
    return angle > pitch_min_angle && angle < pitch_max_angle;
}

inline float clampPitchTarget(float angle) {
    return fminf(fmaxf(angle, pitch_min_angle + pitch_end_stop_margin),
                 pitch_max_angle - pitch_end_stop_margin);
}
