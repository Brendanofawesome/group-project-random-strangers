#include "MT6816.h"

#include <cmath>
#include <common/time_utils.h>

namespace {
constexpr float kRadiansPerCount = _2PI / 16384.0f;
constexpr float kAngleSlack = 8.0f * kRadiansPerCount;
constexpr uint8_t kAngleHighRegister = 0x03;
constexpr uint8_t kAngleLowRegister = 0x04;
constexpr uint8_t kReadCommand = 0x80;
constexpr uint16_t kNoMagnetBit = 0x0002;
constexpr uint32_t kMaxClockSpeed = 15625000; // The datasheet specifies a minimum SCK period of 64 ns.
}

MT6816_custom::MT6816_custom(int chip_select_pin, uint32_t clock_speed, float max_rpm)
    : chip_select_pin_(chip_select_pin), clock_speed_(clock_speed),
      settings_(clock_speed, MSBFIRST, SPI_MODE3),
      max_radians_per_us_(max_rpm * (_2PI / 60000000.0f)) {}

void MT6816_custom::init() {
    init(&SPI);
}

void MT6816_custom::init(SPIClass* spi) {
    error_ = true;
    have_history_ = false;
    spi_ = nullptr;
    angle_prev = 0.0f;
    angle_prev_ts = 0;
    full_rotations = 0;
    vel_angle_prev = 0.0f;
    vel_angle_prev_ts = 0;
    vel_full_rotations = 0;
    velocity = 0.0f;

    if (spi == nullptr || chip_select_pin_ < 0 || clock_speed_ < 500000 || clock_speed_ > kMaxClockSpeed ||
        !std::isfinite(max_radians_per_us_) || max_radians_per_us_ <= 0.0f) {
        return;
    }

    // Set the output latch before enabling the output to avoid a low glitch.
    spi_ = spi;
    digitalWrite(chip_select_pin_, HIGH);
    pinMode(chip_select_pin_, OUTPUT);
    spi_->begin();

    for (uint8_t attempt = 0; attempt < 3 && error_; ++attempt) {
        update();
    }
}

MT6816_custom::Reading MT6816_custom::readTimedAngle() {
    const float angle = getSensorAngle();
    return {angle, static_cast<uint32_t>(_micros())};
}

float MT6816_custom::maxTravel(uint32_t elapsed_us) const {
    return kAngleSlack + max_radians_per_us_ * static_cast<float>(elapsed_us);
}

bool MT6816_custom::plausible(const Reading& newer, const Reading& older) const {
    const float difference = std::fabs(newer.angle - older.angle);
    const float distance = difference > _PI ? _2PI - difference : difference;
    return distance <= maxTravel(newer.time_us - older.time_us);
}

void MT6816_custom::update() {
    error_ = true;
    Reading reading = readTimedAngle();
    if (reading.angle < 0.0f) return;

    if (!have_history_ || maxTravel(reading.time_us - last_.time_us) >= _PI) {
        // Confirm the absolute angle in this update when history is missing or too old.
        const Reading second = readTimedAngle();
        const Reading third = readTimedAngle();
        if (second.angle < 0.0f || third.angle < 0.0f || !plausible(second, reading) ||
            !plausible(third, second) || !plausible(third, reading)) {
            return;
        }
        previous_ = second;
        reading = third;
    } else {
        if (!plausible(reading, last_) || !plausible(reading, previous_)) return;
        previous_ = last_;
    }

    const long timestamp = static_cast<long>(reading.time_us);
    if (have_history_) {
        // Count the nearest wrap. Missing half a turn or more can make the turn count ambiguous.
        const float difference = reading.angle - angle_prev;
        if (difference > _PI) --full_rotations;
        else if (difference < -_PI) ++full_rotations;
    } else {
        vel_angle_prev = reading.angle;
        vel_angle_prev_ts = timestamp;
        vel_full_rotations = full_rotations;
    }

    // FOC uses this angle directly. The turn counter is for multi-turn position and velocity.
    angle_prev = reading.angle;
    angle_prev_ts = timestamp;
    last_ = reading;
    have_history_ = true;
    error_ = false;
}

float MT6816_custom::getSensorAngle() {
    if (spi_ == nullptr) return -1.0f;

    // Keep the pair of register reads together on a shared SPI bus.
    spi_->beginTransaction(settings_);
    const uint16_t high = readRegister(kAngleHighRegister);
    const uint16_t low = readRegister(kAngleLowRegister);
    spi_->endTransaction();
    const uint16_t frame = static_cast<uint16_t>((high << 8) | low);

    // Bit 0 makes the complete 16-bit frame even parity.
    uint16_t parity = frame;
    parity ^= parity >> 8;
    parity ^= parity >> 4;
    parity ^= parity >> 2;
    parity ^= parity >> 1;
    if ((parity & 1u) != 0u || (frame & kNoMagnetBit) != 0u) return -1.0f;

    return static_cast<float>(frame >> 2) * kRadiansPerCount;
}

uint8_t MT6816_custom::readRegister(uint8_t address) {
    const uint16_t command = static_cast<uint16_t>(kReadCommand | address) << 8;

    digitalWrite(chip_select_pin_, LOW);
    delayMicroseconds(1);

    const uint16_t response = spi_->transfer16(command);

    delayMicroseconds(4);
    digitalWrite(chip_select_pin_, HIGH);
    delayMicroseconds(1);

    return static_cast<uint8_t>(response & 0xFFu);
}
