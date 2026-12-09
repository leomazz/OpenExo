#ifndef REAL_TIME_I2C_H
#define REAL_TIME_I2C_H
#include "Arduino.h"

namespace rt_data 
{
    static const int BILATERAL_HIP_ANKLE_RT_LEN = 11;
    static const int BILATERAL_ANKLE_RT_LEN = 11;
    static const int BILATERAL_HIP_RT_LEN = 11;
    static const int BILATERAL_ELBOW_RT_LEN = 11;
    static const int BILATERAL_HIP_ELBOW_RT_LEN = 11;
    static const int BILATERAL_ANKLE_ELBOW_RT_LEN = 11;
    static const int BILATERAL_ARM_RT_LEN = 11;
    static const uint8_t len = BILATERAL_HIP_ANKLE_RT_LEN;
    static float float_values[len];   // was new float(len): ONE float

    static bool new_rt_msg = false;
};

namespace real_time_i2c
{
    void msg(float* data, int len);
    bool poll(float* pack_array);
    void init();
    extern uint32_t last_send_us;   // FSR-free: duration of the last msg() (blocking I2C write)
    extern bool stream_enabled;     // FSR-free: false = GUI paused the real-time stream (no I2C send, no BLE)
};

#endif
