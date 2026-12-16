#ifndef __ADS1X15_H_
#define __ADS1X15_H_

#include <system_error>

#include <ads1x15.hpp>

#include "em_i2c.h"

// ADS1115 (16 bits) or ADS1015 (12 bits) ADC reader sharing an 'EmI2c' bus
class EmAds1x15 {
public:
    enum class Gain {
        Range_6v144 = static_cast<int>(espp::Ads1x15::Gain::TWOTHIRDS),
        Range_4v096 = static_cast<int>(espp::Ads1x15::Gain::ONE),
        Range_2v048 = static_cast<int>(espp::Ads1x15::Gain::TWO),
        Range_1v024 = static_cast<int>(espp::Ads1x15::Gain::FOUR),
        Range_0v512 = static_cast<int>(espp::Ads1x15::Gain::EIGHT),
        Range_0v256 = static_cast<int>(espp::Ads1x15::Gain::SIXTEEN)
    };

    // Tag to select the ADS1015 constructor
    struct Ads1015 {};

    // ADS1115 (16 bits) device
    EmAds1x15(EmI2c& sharedI2c, 
              Gain gain,
              uint8_t address = espp::Ads1x15::DEFAULT_ADDRESS)
        : m_sharedI2c(sharedI2c),
          m_ads(espp::Ads1x15::Ads1115Config{
              .device_address = address,
              .write = writeFn_(),
              .read = readFn_(),
              .gain = static_cast<espp::Ads1x15::Gain>(gain)
          }) 
    {}

    // ADS1015 (12 bits) device
    EmAds1x15(Ads1015 /*tag*/,
              EmI2c& sharedI2c, 
              Gain gain,
              uint8_t address = espp::Ads1x15::DEFAULT_ADDRESS)
        : m_sharedI2c(sharedI2c),
          m_ads(espp::Ads1x15::Ads1015Config{
              .device_address = address,
              .write = writeFn_(),
              .read = readFn_(),
              .gain = static_cast<espp::Ads1x15::Gain>(gain)
          }) 
    {}

    // The I2C callbacks capture 'this': copying/moving would leave them pointing to the source object
    EmAds1x15(const EmAds1x15&) = delete;
    EmAds1x15& operator=(const EmAds1x15&) = delete;
    EmAds1x15(EmAds1x15&&) = delete;
    EmAds1x15& operator=(EmAds1x15&&) = delete;

    // Reads the voltage [V] of the given channel (0..3)
    bool readChannelVoltage(int channel, float& voltage) {
        voltage = 0.0f;
        if (channel < 0 || channel > 3) {
            return false;
        }

        std::error_code ec;
        float millivolts = m_ads.sample_mv(channel, ec);
        if (ec) {
            return false;
        }
        voltage = millivolts / 1000.0f;
        return true;
    }

private:
    espp::BasePeripheral<>::write_fn writeFn_() {
        return [this](uint8_t addr, const uint8_t *data, size_t len) { 
            return this->m_sharedI2c.write(addr, data, len); 
        };
    }

    espp::BasePeripheral<>::read_fn readFn_() {
        return [this](uint8_t addr, uint8_t *data, size_t len) { 
            return this->m_sharedI2c.read(addr, data, len); 
        };
    }

    EmI2c& m_sharedI2c;
    espp::Ads1x15 m_ads;
};


#endif //__ADS1X15_H_
