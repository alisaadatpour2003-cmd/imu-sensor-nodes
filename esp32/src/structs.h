#ifndef STRUCTS_H
#define STRUCTS_H

#include <inttypes.h>

struct __attribute__((packed)) icm_data
{
    float acc_s[3];
    float gyro_s[3];
    // float mag_s[3];
    float quat[4];
    float lacc_s[3];
    int64_t s_time;
    uint8_t battery;
};

struct __attribute__((packed)) imu_data
{
    uint8_t id;
    struct icm_data data;
};

enum app_cmd
{
    APP_TIME_CONFIG,
    APP_AXIS_CONFIG,
};

struct __attribute__((packed)) app_data
{
    enum app_cmd cmd;
    uint8_t cmd_data[8];
};

#endif // STRUCTS_H
