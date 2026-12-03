#ifndef _I2C_BUS_H__
#define _I2C_BUS_H__

#include <stdint.h>

#include <i2c.hpp>

#include "driver/gpio.h"
#include "esp_rom_sys.h"

// NOTE:
// We implement all inline to avoid fixed I2C dependency in the project using this sensor library

// A I2C wrapper around the ESP's one just to have a layer in case
// of future support of new frameworks (e.g. Arduino)
class EmI2c: public espp::I2c {
public:
    EmI2c(gpio_num_t sdaPin,  
          gpio_num_t sclPin, 
          bool autoInit = true,
          i2c_port_t port = (i2c_port_t)-1, 
          uint32_t timeoutMs = 10,
          uint32_t clkSpeed = 100000,
          bool externalPullup = true) :
        espp::I2c(Config {
            .isr_core_id = -1,
            .port = port,
            .sda_io_num = sdaPin,
            .scl_io_num = sclPin,
            .sda_pullup_en = externalPullup ? GPIO_PULLUP_DISABLE : GPIO_PULLUP_ENABLE,
            .scl_pullup_en = externalPullup ? GPIO_PULLUP_DISABLE : GPIO_PULLUP_ENABLE,
            .timeout_ms = timeoutMs,
            .clk_speed = clkSpeed,
            .auto_init = false, // Handled by begin() below so recoverBus_() always runs
            .log_level = espp::Logger::Verbosity::WARN
        }) {
        if (autoInit) {
            begin();
        }
    }

    virtual ~EmI2c() = default;

    virtual bool begin() {
        if (isInitialized()) {
            return true;
        }
        recoverBus_();
        std::error_code err;
        init(err);
        return err.value() == ESP_OK;
    }

    virtual bool end() {
        if (!isInitialized()) {
            return true;
        }
        std::error_code err;
        deinit(err);
        return err.value() == ESP_OK;
    }

    virtual bool reinit() {
        if (!end()) {
            return false;
        }
        return begin();
    }

    virtual bool isInitialized() const { return initialized(); }

    virtual i2c_port_t getPort() const { return config_.port; }
    virtual gpio_num_t getSdaGpio() const { return config_.sda_io_num; }
    virtual gpio_num_t getSclGpio() const { return config_.scl_io_num; }

protected:
    // The 9-clock pulse bus recovery routine
    bool recoverBus_() {
        if (isInitialized()) {
            return false; // Do not bit-bang while peripheral owns the pins
        }

        gpio_num_t sda = getSdaGpio();
        gpio_num_t scl = getSclGpio();

        gpio_config_t io_conf = {};
        io_conf.mode = GPIO_MODE_INPUT_OUTPUT_OD;
        io_conf.pin_bit_mask = (1ULL << sda) | (1ULL << scl);
        io_conf.pull_up_en = config_.sda_pullup_en;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&io_conf);

        gpio_set_level(sda, 1);
        gpio_set_level(scl, 1);
        esp_rom_delay_us(10);

        // If SDA is already HIGH, bus is idle and healthy
        if (gpio_get_level(sda) == 1) {
            return true;
        }

        // Clock SCL up to 9 times to flush a stuck slave shift register
        for (int i = 0; i < 9; i++) {
            gpio_set_level(scl, 0);
            esp_rom_delay_us(10);
            gpio_set_level(scl, 1);
            esp_rom_delay_us(10);

            if (gpio_get_level(sda) == 1) {
                break;
            }
        }

        // Generate a clean STOP condition (SDA LOW -> HIGH while SCL is HIGH)
        gpio_set_level(scl, 0);
        esp_rom_delay_us(10);
        gpio_set_level(sda, 0);
        esp_rom_delay_us(10);
        gpio_set_level(scl, 1);
        esp_rom_delay_us(10);
        gpio_set_level(sda, 1);
        esp_rom_delay_us(10);

        return gpio_get_level(sda) == 1;
    }    
};

#endif //_I2C_BUS_H__
