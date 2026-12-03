#ifndef MT6816_H_
#define MT6816_H_

#include <Arduino.h>
#include <SPI.h>
#include <SimpleFOC.h>
#include <common/base_classes/Sensor.h>

// MT6816 encoder using the four-wire SPI interface.
class MT6816_custom : public Sensor {
public:
    // max_rpm is the highest plausible mechanical speed in either direction.
    explicit MT6816_custom(int chip_select_pin, uint32_t clock_speed = 8000000,
                          float max_rpm = 6000.0f);

    void init() override;
    // For custom pins, configure the bus with spi->begin(...) before init().
    void init(SPIClass* spi);
    void update() override;

    // True until a sample is accepted, or if the latest update was rejected.
    // A rejected update leaves the last accepted angle available to SimpleFOC.
    bool hasError() const { return error_; }

protected:
    // Fresh SPI angle in [0, 2PI), or -1 on a failed frame check.
    float getSensorAngle() override;

private:
    struct Reading {
        float angle;
        uint32_t time_us;
    };

    Reading readTimedAngle();
    float maxTravel(uint32_t elapsed_us) const;
    bool plausible(const Reading& newer, const Reading& older) const;
    uint8_t readRegister(uint8_t address);

    const int chip_select_pin_;
    const uint32_t clock_speed_;
    const SPISettings settings_;
    const float max_radians_per_us_;
    SPIClass* spi_ = nullptr;
    Reading last_{};
    Reading previous_{};
    bool have_history_ = false;
    bool error_ = true;
};

#endif
