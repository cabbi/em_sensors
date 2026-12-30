#ifndef __BMX280_SENSOR_H_
#define __BMX280_SENSOR_H_

#include <stdint.h>

#include "em_log.h"
#include "em_defs.h"
#include "em_i2c.h"

// Action returned by the read fault callback after reaching the fault threshold
enum class FaultCallbackAction : uint8_t {
    SuppressUntilReset = 0, // Fire once for this fault episode until resetReadErrorCount() or a good read
    ResetErrorCount    = 1, // Reset error count to 0 so it can trigger again after threshold errors
};

// The class for reading values from the BME280 and BMP280 devices
class EmBmx280 {
public:
    // Read fault callback prototype.
    // The callback is called when a read error occurs and the number of read errors reaches the defined threshold.
    // Please note that the callback will block the calling thread until it returns.
    // It is recommended to keep the callback short and non-blocking.
    typedef FaultCallbackAction (*ReadFaultCallback)(EmBmx280& sensor, uint8_t errorCount, void* userData);

    static constexpr uint8_t ADDRESS_0 = 0x76;
    static constexpr uint8_t ADDRESS_1 = 0x77;

    // IIR filter coefficients settings (Register 0xF5 config)
    enum class IirFilter : uint8_t {
        OFF      = 0,
        COEFF_2  = 1,
        COEFF_4  = 2,
        COEFF_8  = 3,
        COEFF_16 = 4
    };

    // Normal mode standby time between two measurements (Register 0xF5 config, 't_sb' bits).
    // NOTE: a short standby means almost continuous measurements, i.e. more current
    //       and sensor self-heating (higher temperature readings)!
    enum class StandbyTime : uint8_t {
        MS_0_5  = 0,
        MS_62_5 = 1,
        MS_125  = 2,
        MS_250  = 3,
        MS_500  = 4,
        MS_1000 = 5
    };

    EmBmx280(EmI2c& sharedI2c)
     : m_initialized(false),
       m_i2c(sharedI2c),
       m_addr(0),
       m_filter(IirFilter::OFF),
       m_standby(StandbyTime::MS_500),
       m_isBme280(false),
       m_onReadError(nullptr),
       m_errorCallbackThreshold(1),
       m_errorCallbackUserData(nullptr),
       m_readErrorCount(0),
       m_callbackSuppressed(false),
       m_inCallback(false) {}

    ~EmBmx280() = default;

    bool isInitialized() const {
        return m_initialized;
    }

    bool isBme280() const { 
        return m_initialized && m_isBme280; 
    }

    bool isBmp280() const { 
        return m_initialized && !m_isBme280; 
    }
    
    const char* getDeviceName() const {
        if (!m_initialized) {
            return "<unknown>";
        }
        return isBme280() ? "BME280" : "BMP280";
    }

    bool begin(uint8_t addr,
               IirFilter filter = IirFilter::OFF,
               StandbyTime standby = StandbyTime::MS_500);

    // Read temperature [deg.C] and pressure [hPa] data
    bool read(float &temperature, float &pressure) {
        return read_(temperature, pressure, nullptr);
    }   

    // Read temperature [deg.C], pressure [hPa] and humidity [%] (BME280 ONLY!)
    bool read(float &temperature, float &pressure, float &humidity) {
        return read_(temperature, pressure, &humidity);
    }

    // Soft-reset the sensor into sleep/default state and clear initialization
    bool end() {
        bool success = false;
        if (m_addr != 0) {
            // Register 0xE0 = 0xB6 triggers a full Power-On Reset (returns sensor to Sleep Mode)
            success = write_register_(0xE0, 0xB6);
            if (success) {
                tDelay(5, true); // Wait for NVM calibration reload (~2 ms per datasheet)
            }
        }
        m_initialized = false;
        m_addr = 0;
        // We do not reset the filter member since it can be reused in the 'reinit' method!
        m_isBme280 = false;
        m_readErrorCount = 0;
        m_callbackSuppressed = false;
        return success;
    } 

    bool reinit() {
        uint8_t prevAddr = m_addr;
        end();
        if (prevAddr == 0) {
            return false;
        }
        return begin(prevAddr, m_filter, m_standby);
    }    

    void setReadFaultCallback(ReadFaultCallback cb, 
                              uint8_t threshold = 10, 
                              void* userData = nullptr) {
        m_onReadError = cb;
        m_errorCallbackThreshold = (threshold == 0) ? 1 : threshold;
        m_errorCallbackUserData = userData;
        m_callbackSuppressed = false;
    }

    void clearReadFaultCallback() {
        m_onReadError = nullptr;
        m_errorCallbackThreshold = 1;
        m_errorCallbackUserData = nullptr;
        m_callbackSuppressed = false;
    }

    void resetReadErrorCount() {
        m_readErrorCount = 0;
        m_callbackSuppressed = false;
    }

private:
    void recordReadError_() {
        if (m_readErrorCount < UINT8_MAX) {
            ++m_readErrorCount;
        }
        // NOTE: 'm_inCallback' avoids recursion if the callback reads the sensor (and fails again)
        if (!m_callbackSuppressed &&
            !m_inCallback &&
            m_onReadError != nullptr &&
            m_readErrorCount >= m_errorCallbackThreshold) {
            m_inCallback = true;
            FaultCallbackAction action = m_onReadError(*this, m_readErrorCount, m_errorCallbackUserData);
            m_inCallback = false;
            if (action == FaultCallbackAction::ResetErrorCount) {
                m_readErrorCount = 0;
                m_callbackSuppressed = false;
            } else {
                m_callbackSuppressed = true;
            }
        }
    }

    bool read_(float &temperature, float &pressure, float *humidity);

    bool write_register_(uint8_t reg, uint8_t value) {
        uint8_t data[2] = { reg, value };
        return m_i2c.write(m_addr, data, 2);
    }

    bool read_register_(uint8_t reg, uint8_t* buffer, size_t length) {
        return m_i2c.write_read(m_addr, &reg, 1, buffer, length);
    }

    bool m_initialized;
    EmI2c& m_i2c;
    uint8_t m_addr;
    IirFilter m_filter;
    StandbyTime m_standby;
    bool m_isBme280;

    ReadFaultCallback m_onReadError;
    uint8_t m_errorCallbackThreshold;
    void* m_errorCallbackUserData;   
    ts_uint8 m_readErrorCount;
    bool m_callbackSuppressed;
    bool m_inCallback;

    // T & P Calib coefficients
    uint16_t dig_T1; int16_t dig_T2; int16_t dig_T3;
    uint16_t dig_P1; int16_t dig_P2; int16_t dig_P3; int16_t dig_P4;
    int16_t dig_P5;  int16_t dig_P6; int16_t dig_P7; int16_t dig_P8; int16_t dig_P9;
    
    // Humidity Calib coefficients
    uint8_t dig_H1;  int16_t dig_H2; uint8_t dig_H3; int16_t dig_H4; int16_t dig_H5; int8_t dig_H6;
};

// NOTE:
// We implement all inline to avoid fixed I2C dependency in the project using this sensor library

inline bool EmBmx280::begin(uint8_t addr, IirFilter filter, StandbyTime standby) {
    // Already initialized with this address?
    if (m_initialized && m_addr == addr) {
        return true;
    }

    m_addr = addr;
    m_filter = filter;
    m_standby = standby;
    m_initialized = false;
    // NOTE: the read error count and the callback suppression are NOT reset here: a fault
    //       episode ends only on a good read (or by 'end'/'resetReadErrorCount'). Resetting
    //       them here would keep the count below the callback threshold whenever the caller
    //       retries 'begin' between failed reads (i.e. the read fault callback never called).

    uint8_t id = 0;
    // Read Hardware Chip ID (Register 0xD0)
    if (!read_register_(0xD0, &id, 1)) {
        return false;
    }

    if (id == 0x60) {
        m_isBme280 = true; // Sensor is a BME280 (With Humidity tracking)
    } else if (id == 0x58) {
        m_isBme280 = false; // Sensor is a BMP280 (Temperature & Pressure only)
    } else {
        return false; // Unknown hardware architecture identifier
    }

    // Enter sleep mode first (Register 0xF4 = 0): the sensor keeps running in normal mode across
    // an ESP reboot, and writes to the config register (0xF5) "may be ignored" in normal mode.
    if (!write_register_(0xF4, 0x00)) {
        return false;
    }

    // Read standard T & P calibration coefficients (Registers 0x88 to 0xA1 = 24 bytes)
    uint8_t calib[24]; 
    if (!read_register_(0x88, calib, 24)) return false;

    dig_T1 = (uint16_t)((calib[1] << 8) | calib[0]);
    dig_T2 = (int16_t)((calib[3] << 8)  | calib[2]);
    dig_T3 = (int16_t)((calib[5] << 8)  | calib[4]);
    dig_P1 = (uint16_t)((calib[7] << 8) | calib[6]);
    dig_P2 = (int16_t)((calib[9] << 8)  | calib[8]);
    dig_P3 = (int16_t)((calib[11] << 8) | calib[10]);
    dig_P4 = (int16_t)((calib[13] << 8) | calib[12]);
    dig_P5 = (int16_t)((calib[15] << 8) | calib[14]);
    dig_P6 = (int16_t)((calib[17] << 8) | calib[16]);
    dig_P7 = (int16_t)((calib[19] << 8) | calib[18]);
    dig_P8 = (int16_t)((calib[21] << 8) | calib[20]);
    dig_P9 = (int16_t)((calib[23] << 8) | calib[22]);

    // Read BME280-specific humidity calibration coefficients
    if (m_isBme280) {
        uint8_t h_calib_1;
        if (!read_register_(0xA1, &h_calib_1, 1)) return false;
        dig_H1 = h_calib_1;

        // Reads 7 bytes mapping to registers 0xE1 through 0xE7 sequentially
        uint8_t h_calib_2[7]; 
        if (!read_register_(0xE1, h_calib_2, 7)) return false;
        
        dig_H2 = (int16_t)((h_calib_2[1] << 8) | h_calib_2[0]);
        dig_H3 = h_calib_2[2];

        // Correct mapping of bitwise segments according to Bosch packaging rules
        int16_t raw_h4 = ((int16_t)h_calib_2[3] << 4) | (h_calib_2[4] & 0x0F);
        int16_t raw_h5 = ((int16_t)h_calib_2[5] << 4) | (h_calib_2[4] >> 4);

        // Manual 12-bit to 16-bit sign extension to prevent offset truncation
        dig_H4 = (raw_h4 & 0x0800) ? (raw_h4 | 0xF000) : (raw_h4 & 0x0FFF);
        dig_H5 = (raw_h5 & 0x0800) ? (raw_h5 | 0xF000) : (raw_h5 & 0x0FFF);

        dig_H6 = (int8_t)h_calib_2[6];

        // Set BME280 humidity oversampling to x1 (Register 0xF2)
        if (!write_register_(0xF2, 0x01)) return false;
    }

    // Configure standby time (bits 7..5) and IIR filter (bits 4..2) inside config register (0xF5)
    uint8_t config_val = static_cast<uint8_t>((static_cast<uint8_t>(standby) << 5) |
                                              (static_cast<uint8_t>(filter) << 2));
    if (!write_register_(0xF5, config_val)) {
        return false;
    }

    // Configure operational mode: Normal Mode, Temp x1, Press x1 (Register 0xF4)
    uint8_t ctrl_meas = (1 << 5) | (1 << 2) | 3; 
    if (!write_register_(0xF4, ctrl_meas)) {
        return false;
    }

    // The first measurement starts right away: it takes up to ~9.3 ms (T, P and H with x1 oversampling)
    tDelay(15, true);
    m_initialized = true;
    return true;
}

inline bool EmBmx280::read_(float& temperature, float& pressure, float* humidity) {
    temperature = 0;
    pressure = 0;
    if (humidity) *humidity = 0;
    if (!m_initialized) {
        recordReadError_();
        return false;
    } 

    size_t read_len = m_isBme280 ? 8 : 6;
    uint8_t data[8]; 
    
    if (!read_register_(0xF7, data, read_len)) {
        m_initialized = false;
        recordReadError_();
        return false;
    }

    // Process 20-bit raw analog signals
    int32_t adc_P = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | ((int32_t)data[2] >> 4);
    int32_t adc_T = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | ((int32_t)data[5] >> 4);

    // 0x80000 is the Power-On Reset value when the sensor is in Sleep Mode (unconfigured after reconnect)
    if (adc_T == 0x80000 || adc_P == 0x80000) {
        m_initialized = false;
        recordReadError_();
        return false;
    }

    // Temperature Compensation Formula
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    int32_t t_fine = var1 + var2;
    temperature = ((t_fine * 5 + 128) >> 8) / 100.0f;

    // Pressure Compensation Formula
    int64_t p_var1 = ((int64_t)t_fine) - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)dig_P3) >> 8) + ((p_var1 * (int64_t)dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)dig_P1) >> 33;

    if (p_var1 == 0) {
        pressure = 0.0f; // Avoid division by zero fault conditions
    } else {
        int64_t p = 1048576 - adc_P;
        p = (((p << 31) - p_var2) * 3125) / p_var1;
        p_var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        p_var2 = (((int64_t)dig_P8) * p) >> 19;
        p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)dig_P7) << 4);
        pressure = (float)p / 25600.0f;
    }

    // Humidity Compensation Formula (BME280 only)
    if (humidity != nullptr) {
        if (m_isBme280) {
            int32_t adc_H = ((int32_t)data[6] << 8) | data[7];
            // 0x8000 is the reset value: humidity not measured (e.g. sensor reset/unconfigured)
            if (adc_H == 0x8000) {
                temperature = 0;
                pressure = 0;
                *humidity = 0;
                m_initialized = false;
                recordReadError_();
                return false;
            }
            int32_t v_x1_u32r = (t_fine - ((int32_t)76800));
            
            v_x1_u32r = (((((adc_H << 14) - (((int32_t)dig_H4) << 20) - (((int32_t)dig_H5) * v_x1_u32r)) +
                            ((int32_t)16384)) >> 15) * (((((((v_x1_u32r * ((int32_t)dig_H6)) >> 10) *
                            (((v_x1_u32r * ((int32_t)dig_H3)) >> 11) + ((int32_t)32768))) >> 10) +
                            ((int32_t)2097152)) * ((int32_t)dig_H2) + 8192) >> 14));
            
            v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)dig_H1)) >> 4));
            v_x1_u32r = (v_x1_u32r < 0 ? 0 : v_x1_u32r);
            v_x1_u32r = (v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r);
            *humidity = (float)(v_x1_u32r >> 12) / 1024.0f;
        } else {
            *humidity = 0.0f; // Explicit safety zero out for standard BMP units
        }
    }
    // Read was successful, lets reset the error counter and suppression state
    m_readErrorCount = 0;
    m_callbackSuppressed = false;
    return true;
}

#endif //__BMX280_SENSOR_H_