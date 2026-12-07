// ICM20948Library.h
#ifndef ICM20948LIB_H
#define ICM20948LIB_H

#include <Wire.h>
#include <Arduino.h>
#include <Arduino-ICM20948.h>

bool beginI2C(ArduinoICM20948 &icm20948, const ArduinoICM20948Settings &settings, const uint8_t number_i2c_addr, uint8_t *addresses);

void getQuat6Data(ArduinoICM20948 &icm20948, float *s);

void getQuat9Data(ArduinoICM20948 &icm20948, float *s);

void getAccelData(ArduinoICM20948 &icm20948, float *s);

void getGyroData(ArduinoICM20948 &icm20948, float *s);

void getMagData(ArduinoICM20948 &icm20948, float *s);

void getLinearAccelData(ArduinoICM20948 &icm20948, float *s);

#endif
