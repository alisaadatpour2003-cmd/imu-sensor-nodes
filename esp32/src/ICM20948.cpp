#include "ICM20948.h"
#include <Arduino-ICM20948.h>

bool beginI2C(ArduinoICM20948 &icm20948, const ArduinoICM20948Settings &settings, const uint8_t number_i2c_addr, uint8_t *addresses)
{
    uint8_t icm_addr;
    bool icm_found = false;
    uint8_t error;
    for (uint8_t add_int = 0; add_int < number_i2c_addr; add_int++)
    {
        Serial.printf("Scanning 0x%02X for slave...", addresses[add_int]);
        Wire.beginTransmission(addresses[add_int]);
        error = Wire.endTransmission();
        if (error == 0)
        {
            Serial.println("found.");
            if (addresses[add_int] == 0x69 || addresses[add_int] == 0x68)
            {
                Serial.println("\t- address is ICM.");
                icm_addr = addresses[add_int];
                icm_found = true;
            }
        }
    }
    if (icm_found)
    {
        icm20948.init(settings);
    }
    return icm_found;
}

void getQuat6Data(ArduinoICM20948 &icm20948, float *s)
{
    if (icm20948.quat6DataIsReady())
    {
        icm20948.readQuat6Data(s, s + 1, s + 2, s + 3);
    }
}

void getQuat9Data(ArduinoICM20948 &icm20948, float *s)
{
    if (icm20948.quat9DataIsReady())
    {
        icm20948.readQuat9Data(s, s + 1, s + 2, s + 3);
    }
}

void getAccelData(ArduinoICM20948 &icm20948, float *s)
{
    if (icm20948.accelDataIsReady())
    {
        icm20948.readAccelData(s, s + 1, s + 2);
    }
}

void getGyroData(ArduinoICM20948 &icm20948, float *s)
{
    if (icm20948.gyroDataIsReady())
    {
        icm20948.readGyroData(s, s + 1, s + 2);
    }
}

void getMagData(ArduinoICM20948 &icm20948, float *s)
{
    if (icm20948.magDataIsReady())
    {
        icm20948.readMagData(s, s + 1, s + 2);
    }
}

void getLinearAccelData(ArduinoICM20948 &icm20948, float *s)
{
    if (icm20948.linearAccelDataIsReady())
    {
        icm20948.readLinearAccelData(s, s + 1, s + 2);
    }
}
