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
        raw.compact = false;
        raw.count++;
        raw.fresh = true;
    }

    void store_compact(const uint8_t* b, uint8_t len)
    {
        if (len < COMPACT_LEN) { raw.rejected++; return; }
        int16_t v[6];
        for (int i = 0; i < 6; i++) v[i] = (int16_t)((uint16_t)b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));
        const uint16_t seq = (uint16_t)(b[12] | (b[13] << 8));
        const uint32_t nus = (uint32_t)b[14] | ((uint32_t)b[15] << 8) | ((uint32_t)b[16] << 16) | ((uint32_t)b[17] << 24);
        const uint8_t flags = b[18];

        // Same axes as the Arduino_BMI270_BMM150 library on the Nano 33 BLE
        // (validated against it on the spare Nano: x = -y, y = -x, z = z).
        raw.acc_g[0]    = -(float)v[1] / PELVIS_ACC_LSB_PER_G;
        raw.acc_g[1]    = -(float)v[0] / PELVIS_ACC_LSB_PER_G;
        raw.acc_g[2]    =  (float)v[2] / PELVIS_ACC_LSB_PER_G;
        raw.gyro_dps[0] = -(float)v[4] / PELVIS_GYR_LSB_PER_DPS;
        raw.gyro_dps[1] = -(float)v[3] / PELVIS_GYR_LSB_PER_DPS;
        raw.gyro_dps[2] =  (float)v[5] / PELVIS_GYR_LSB_PER_DPS;
        if (flags & 0x02) raw.saturated++;     // full scale: clipped, not corrupted
        raw.cfg_ok = (flags & 0x01) != 0;
        raw.seq = (float)seq;
        raw.nano_us = nus;
        raw.nano_ms = (float)((nus / 1000UL) % 1000000UL);
        raw.rx_us = micros();
        raw.compact = true;
        raw.count++;
        raw.fresh = true;
    }

    void update()
    {
        static bool initialised = false;
        static uint32_t last_us = 0;       // Teensy receive time (original message)
        static uint32_t last_nano_us = 0;  // Nano read time (compact message)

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
            last_nano_us = raw.nano_us;
            return;
        }

        // Interval between samples: the Nano's own read time when available
        // (no Teensy loop jitter), otherwise the Teensy receive time.
        float dt = raw.compact ? (float)(uint32_t)(raw.nano_us - last_nano_us) * 1e-6f
                               : (float)(uint32_t)(raw.rx_us - last_us) * 1e-6f;
        last_us = raw.rx_us;
        last_nano_us = raw.nano_us;
        if (dt <= 0.0f || dt > 0.1f) dt = (float)NANO_IMU_PERIOD_US * 1e-6f;

        // Complementary filter with a time constant (same behaviour at any rate)
        const float w = PELVIS_CF_TAU_S / (PELVIS_CF_TAU_S + dt);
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

#if defined(NANO33_IMU_BMI270) && NANO_IMU_FAST
    /* Direct BMI270 access on the internal bus (same device the library uses). */
    namespace bmi
    {
        const uint8_t ADDR      = 0x68;
        const uint8_t DATA      = 0x0C;   // acc x,y,z then gyr x,y,z (12 bytes)
        const uint8_t ACC_CONF  = 0x40;
        const uint8_t ACC_RANGE = 0x41;
        const uint8_t GYR_CONF  = 0x42;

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
        static uint8_t read_reg(uint8_t reg) { uint8_t v = 0xFF; read_regs(reg, &v, 1); return v; }
    }
    static bool _cfg_ok = false;
#endif

    bool begin()
    {
#ifdef NANO33_IMU_BMI270
        _ok = IMU.begin();
  #if NANO_IMU_FAST
        if (_ok)
        {
            Wire1.setClock(NANO_IMU_I2C_HZ);
            bmi::write_reg(bmi::ACC_RANGE, NANO_IMU_ACC_RANGE); delay(2);
            bmi::write_reg(bmi::ACC_CONF,  NANO_IMU_ACC_CONF);  delay(2);
            bmi::write_reg(bmi::GYR_CONF,  NANO_IMU_GYR_CONF);  delay(2);
            const uint8_t ar = bmi::read_reg(bmi::ACC_RANGE);
            const uint8_t ac = bmi::read_reg(bmi::ACC_CONF);
            const uint8_t gc = bmi::read_reg(bmi::GYR_CONF);
            _cfg_ok = ((ar & 0x03) == NANO_IMU_ACC_RANGE) && (ac == NANO_IMU_ACC_CONF) && (gc == NANO_IMU_GYR_CONF);
            Serial.print("Pelvis IMU: ACC_RANGE=0x"); Serial.print(ar, HEX);
            Serial.print(" ACC_CONF=0x"); Serial.print(ac, HEX);
            Serial.print(" GYR_CONF=0x"); Serial.print(gc, HEX);
            Serial.println(_cfg_ok ? " (OK: 200 Hz, +-8 g, normal filter)" : " (MISMATCH)");
        }
  #endif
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

#if defined(NANO33_IMU_BMI270) && NANO_IMU_FAST
    /* Read 12 bytes; send only a new sample. The check starts at 90% of the
     * period after the last sample; a read that returns the same bytes as the
     * previous one (sensor not updated yet) is dropped and retried on the next
     * loop. So the sensor's clock sets the rate: no repeated and no skipped
     * samples (on the spare Nano a fixed 10 ms timer repeated ~1%). */
    void update()
    {
        static uint32_t last_us = 0;
        static uint16_t seq = 0;
        static uint8_t prev[12] = {0};
        if (!_ok) return;

        const uint32_t now = micros();
        if ((uint32_t)(now - last_us) < (NANO_IMU_PERIOD_US * 9UL) / 10UL) return;

        uint8_t pkt[pelvis_imu::COMPACT_LEN] = {0};
        if (!bmi::read_regs(bmi::DATA, pkt, 12)) return;
        if (memcmp(pkt, prev, 12) == 0) return;        // not updated yet
        memcpy(prev, pkt, 12);
        last_us = now;

        bool sat = false;
        for (int i = 0; i < 3; i++)
        {
            const int16_t a = (int16_t)(pkt[2 * i] | (pkt[2 * i + 1] << 8));
            if (a == 32767 || a == -32768) sat = true;
        }
        pkt[12] = (uint8_t)(seq & 0xFF);
        pkt[13] = (uint8_t)(seq >> 8);
        pkt[14] = (uint8_t)(now & 0xFF);
        pkt[15] = (uint8_t)((now >> 8) & 0xFF);
        pkt[16] = (uint8_t)((now >> 16) & 0xFF);
        pkt[17] = (uint8_t)((now >> 24) & 0xFF);
        pkt[18] = (_cfg_ok ? 0x01 : 0x00) | (sat ? 0x02 : 0x00);
        seq++;

        // The UART layer sends float buffers byte by byte (memcpy); the bytes
        // go out unchanged and the Teensy unpacks this command as raw bytes.
        float buf[pelvis_imu::COMPACT_LEN / 4];
        memcpy(buf, pkt, pelvis_imu::COMPACT_LEN);
        UARTHandler::get_instance()->UART_msg(UART_command_names::update_pelvis_imu_raw,
                                              pelvis_imu::COMPACT_LEN / 4, 0, buf);
    }
#else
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
#endif
}
#endif
