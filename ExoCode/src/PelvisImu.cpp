#include "PelvisImu.h"
#include "UARTHandler.h"
#include "uart_commands.h"
#include <math.h>

namespace pelvis_imu
{
    RawSample raw;
    State state;
}

/* ========================================================================
 * Teensy side
 * ======================================================================== */
#if defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)

namespace pelvis_imu
{
    void store_message(const float* data, uint8_t len)
    {
        if (len < MSG_LEN) return;
        // Reject corrupted UART frames (LOG002: ~2% of the samples had values
        // like 1e38): plausible ranges for a pelvis IMU.
        for (int i = 0; i < 3; i++)
        {
            if (!isfinite(data[i]) || fabsf(data[i]) > 8.0f) { raw.rejected++; return; }
            if (!isfinite(data[3 + i]) || fabsf(data[3 + i]) > 2000.0f) { raw.rejected++; return; }
        }
        for (int i = 0; i < 3; i++)
        {
            raw.acc_g[i] = data[i];
            raw.gyro_dps[i] = data[3 + i];
        }
        raw.seq = data[6];
        raw.nano_ms = data[7];
        raw.rx_us = micros();
        raw.count++;
        raw.fresh = true;
    }

    void update()
    {
        static bool initialised = false;
        static uint32_t last_us = 0;

        const uint32_t now = micros();
        state.age_us = (raw.count > 0) ? (uint32_t)(now - raw.rx_us) : 0xFFFFFFFFUL;
        state.ok = (raw.count > 0) && (state.age_us < PELVIS_IMU_TIMEOUT_US);

        if (!raw.fresh) return;   // filter advances only with new samples
        raw.fresh = false;

        const float a_vert = PELVIS_SIGN_VERTICAL * raw.acc_g[PELVIS_AXIS_VERTICAL];
        const float a_fwd  = PELVIS_SIGN_FORWARD  * raw.acc_g[PELVIS_AXIS_FORWARD];
        const float g_lat  = PELVIS_SIGN_LATERAL  * raw.gyro_dps[PELVIS_AXIS_LATERAL];

        // Anterior tilt moves the "up" axis toward the front: gravity appears
        // on the forward axis with positive sign.
        const float tilt_acc = atan2f(a_fwd, a_vert) * 57.2957795f;
        state.tilt_acc_deg = tilt_acc;
        state.tilt_rate_dps = g_lat;

        if (!initialised)
        {
            state.tilt_deg = tilt_acc;
            initialised = true;
            last_us = raw.rx_us;
            return;
        }

        float dt = (float)(uint32_t)(raw.rx_us - last_us) * 1e-6f;
        last_us = raw.rx_us;
        if (dt <= 0.0f || dt > 0.1f) dt = (float)NANO_IMU_PERIOD_US * 1e-6f;

        const float w = PELVIS_CF_GYRO_WEIGHT;
        state.tilt_deg = w * (state.tilt_deg + g_lat * dt) + (1.0f - w) * tilt_acc;
    }
}
#endif

/* ========================================================================
 * Nano 33 BLE side
 * ======================================================================== */
#if defined(ARDUINO_ARDUINO_NANO33BLE)

#ifdef NANO33_IMU_BMI270
  #include <Arduino_BMI270_BMM150.h>   // Library: "Arduino_BMI270_BMM150" (Nano 33 BLE Rev2)
#else
  #include <Wire.h>                     // LSM9DS1 read directly (no external library)
#endif

namespace nano_pelvis_imu
{
    static bool _ok = false;

#ifndef NANO33_IMU_BMI270
    /* Minimal LSM9DS1 accelerometer/gyroscope reader on the Nano 33 BLE internal
     * I2C bus (Wire1). Same settings and scaling as the Arduino_LSM9DS1 library:
     * 119 Hz, accel +-4 g, gyro +-2000 deg/s. Magnetometer not used. */
    namespace lsm
    {
        const uint8_t ADDR         = 0x6B;
        const uint8_t WHO_AM_I     = 0x0F;   // expected 0x68
        const uint8_t CTRL_REG1_G  = 0x10;
        const uint8_t STATUS_REG   = 0x17;
        const uint8_t OUT_X_L_G    = 0x18;
        const uint8_t CTRL_REG6_XL = 0x20;
        const uint8_t CTRL_REG8    = 0x22;
        const uint8_t OUT_X_L_XL   = 0x28;

        static bool write_reg(uint8_t reg, uint8_t val)
        {
            Wire1.beginTransmission(ADDR);
            Wire1.write(reg);
            Wire1.write(val);
            return Wire1.endTransmission() == 0;
        }

        static bool read_regs(uint8_t reg, uint8_t* buf, uint8_t n)
        {
            Wire1.beginTransmission(ADDR);
            Wire1.write(reg);
            if (Wire1.endTransmission(false) != 0) return false;
            if (Wire1.requestFrom(ADDR, n) != n) return false;
            for (uint8_t i = 0; i < n; i++) buf[i] = Wire1.read();
            return true;
        }

        static bool begin()
        {
            Wire1.begin();
            write_reg(CTRL_REG8, 0x05);       // software reset, register auto-increment
            delay(10);
            uint8_t id = 0;
            if (!read_regs(WHO_AM_I, &id, 1) || id != 0x68) return false;
            write_reg(CTRL_REG1_G, 0x78);     // 119 Hz, 2000 deg/s
            write_reg(CTRL_REG6_XL, 0x70);    // 119 Hz, 4 g
            return true;
        }

        static bool data_ready()
        {
            uint8_t st = 0;
            return read_regs(STATUS_REG, &st, 1) && ((st & 0x03) == 0x03);   // XLDA and GDA
        }

        static bool read_xyz(uint8_t reg, float scale, float& x, float& y, float& z)
        {
            uint8_t b[6];
            if (!read_regs(reg, b, 6)) return false;
            x = (int16_t)(b[0] | (b[1] << 8)) * scale;
            y = (int16_t)(b[2] | (b[3] << 8)) * scale;
            z = (int16_t)(b[4] | (b[5] << 8)) * scale;
            return true;
        }
    }
#endif

    bool begin()
    {
#ifdef NANO33_IMU_BMI270
        _ok = IMU.begin();
#else
        _ok = lsm::begin();
        if (!_ok)
        {
            Serial.println("LSM9DS1 not found (WHO_AM_I). If the board is a Nano 33 BLE Rev2,");
            Serial.println("enable NANO33_IMU_BMI270 in FsrFreeConfig.h and install Arduino_BMI270_BMM150.");
        }
#endif
        return _ok;
    }

    void update()
    {
        static uint32_t last_us = 0;
        static uint32_t seq = 0;
        if (!_ok) return;

        const uint32_t now = micros();
        if ((uint32_t)(now - last_us) < NANO_IMU_PERIOD_US) return;

        float ax, ay, az, gx, gy, gz;
#ifdef NANO33_IMU_BMI270
        if (!(IMU.accelerationAvailable() && IMU.gyroscopeAvailable())) return;
        last_us = now;
        IMU.readAcceleration(ax, ay, az);   // g
        IMU.readGyroscope(gx, gy, gz);      // deg/s
#else
        if (!lsm::data_ready()) return;
        last_us = now;
        if (!lsm::read_xyz(lsm::OUT_X_L_XL, 4.0f / 32768.0f, ax, ay, az)) return;      // g
        if (!lsm::read_xyz(lsm::OUT_X_L_G, 2000.0f / 32768.0f, gx, gy, gz)) return;    // deg/s
#endif

        float data[pelvis_imu::MSG_LEN] = {ax, ay, az, gx, gy, gz,
                                           (float)(seq % 1000000UL), (float)(millis() % 1000000UL)};
        seq++;
        UARTHandler::get_instance()->UART_msg(UART_command_names::update_pelvis_imu,
                                              pelvis_imu::MSG_LEN, 0, data);
    }
}
#endif
