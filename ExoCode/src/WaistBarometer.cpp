// Not used by ExoCode; disabled by default so the Nano build does not need
// the Arduino_LPS22HB library (Nano 33 BLE Sense only). Set to 1 to enable.
#ifndef USE_WAIST_BAROMETER
#define USE_WAIST_BAROMETER 0
#endif
#if defined(ARDUINO_ARDUINO_NANO33BLE) && USE_WAIST_BAROMETER

#include "WaistBarometer.h"
#include "Logger.h"
#include <Arduino_LPS22HB.h>


WaistBarometer::WaistBarometer(pressure_unit_t desired_unit)
{
    _unit = desired_unit;
    if (!BARO.begin()) {
        //logger::println("Failed to initialize pressure sensor!");
    }
}

float WaistBarometer::getPressure()
{
    float pressure = BARO.readPressure();
    if (_unit == unit_Pa)
    {
        pressure *= 1000;
    }
    //TODO: Conversion for other units
    return pressure;
}

#endif