#include "Arduino-ICM20948.h"
#include "ICM20948.h"
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_wifi.h>
#include <sys/time.h>
#include "structs.h"
#include "peer_config.h"

// Battery
#define analogPin 4
long buff;
int adcValue = 0;
// ICM
const uint8_t number_i2c_addr = 2;
uint8_t poss_addresses[number_i2c_addr] = {0X69, 0X68};
uint8_t ICM_address;
bool ICM_found = false;
imu_data ICMReading;
// Application
unsigned long startTime;
const long interval = 10;
unsigned long previousMillis = 0;
bool timeSynced = false;
bool nodeReady = false;
app_data AppReadings;
// ESP-NOW
esp_now_peer_info_t peerInfo;
// ICM-Axis mode
uint8_t incoming_mode = 6;
// clang-format off
ArduinoICM20948 icm20948;
ArduinoICM20948Settings icmSettings =
{
  .i2c_speed                    = 400000 ,// i2c clock speed
  .is_SPI                       = false  ,// Enable SPI, if disable use i2c
  /* .cs_pin                    = 10     ,// SPI chip select pin */
  .spi_speed                    = 7000000,// SPI clock speed in Hz, max speed is 7MHz
  .mode                         = 1      ,// 0 = low power mode, 1 = high performance mode
  .enable_gyroscope             = true   ,// Enables gyroscope output
  .enable_accelerometer         = true   ,// Enables accelerometer output
  .enable_magnetometer          = true   ,// Enables magnetometer output // Enables quaternion output
  .enable_gravity               = true   ,// Enables gravity vector output
  .enable_linearAcceleration    = true   ,// Enables linear acceleration output
  .enable_quaternion6           = true   ,// Enables quaternion 6DOF output
  .enable_quaternion9           = true   ,// Enables quaternion 9DOF output
  .gyroscope_frequency          = 225    ,// Max frequency = 225, min frequency = 1
  .accelerometer_frequency      = 225   ,// Max frequency = 225, min frequency = 1
  .magnetometer_frequency       = 70     ,// Max frequency = 70, min frequency = 1
  .gravity_frequency            = 70     ,// Max frequency = 225, min frequency = 1
  .linearAcceleration_frequency = 225    ,// Max frequency = 225, min frequency = 1
  .quaternion6_frequency        = 225    ,// Max frequency = 225, min frequency = 50
  .quaternion9_frequency        = 225   ,// Max frequency = 225, min frequency = 50
  .har_frequency                = 50     ,// Max frequency = 225, min frequency = 50
  .steps_frequency              = 50     ,// Max frequency = 225, min frequency = 50
};
// clang-format on

// void adjustTimeus(const int64_t &timeus)
// {
//   const struct timespec ts = {
//       .tv_sec = timeus / 1000000,
//       .tv_nsec = (timeus % 1000000) * 1000,
//   };
//   clock_settime(CLOCK_REALTIME, &ts);
// }
void adjustTimeus(const int64_t &timeus) // VERSION_2
{
  struct timeval tv;
  tv.tv_sec = timeus / 1000000;
  tv.tv_usec = timeus % 1000000;
  settimeofday(&tv, NULL);
}
int64_t getTimeus()
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) // VERSION_2
{
  Serial.println("rec");
  if (len != sizeof(AppReadings) || memcmp(mac, peerAddress, sizeof(peerAddress)) != 0)
    return;
  memcpy(&AppReadings, incomingData, sizeof(AppReadings));

  switch (AppReadings.cmd)
  {
  case APP_TIME_CONFIG:
  {
    int64_t s_time;
    memcpy(&s_time, AppReadings.cmd_data, sizeof(int64_t));

    Serial.print("Received Time: ");
    Serial.println(s_time);

    adjustTimeus(s_time);

    timeSynced = true;

    Serial.println("Time synced!");
    break;
  }

  case APP_AXIS_CONFIG:
  {
    uint8_t axis_mode;
    memcpy(&axis_mode, AppReadings.cmd_data, sizeof(uint8_t));
    incoming_mode = axis_mode;
    Serial.printf("Axis Mode changed to %d\r\n", axis_mode);
    break;
  }

  default:
    Serial.printf("Unknown command : %d", AppReadings.cmd);
  }
}
// void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len)
// {
//   memcpy(&AppReadings, incomingData, len);
//   switch (AppReadings.cmd)
//   {
//   case APP_AXIS_CONFIG:
//     uint8_t axis_mode;
//     memcpy(&axis_mode, AppReadings.cmd_data, sizeof(uint8_t));
//     incoming_mode = axis_mode;
//     Serial.printf("Axis Mode changed to %d\r\n", axis_mode);
//     break;
//   case APP_TIME_CONFIG:
//     int64_t s_time;
//     memcpy(&s_time, AppReadings.cmd_data, sizeof(int64_t));
//     Serial.printf("RecvTime: %" PRId64, s_time);
//     adjustTimeus(s_time);
//     break;
//   default:
//     Serial.printf("Unknown command : %d", AppReadings.cmd);
//   }
// }
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
  if (status == ESP_NOW_SEND_SUCCESS)
  {
    // Serial.println("ACK");
  }
  else
  {
    // Serial.println("Failed to add peer");
  }
}

void setup()
{
  // Init Serial Monitor
  Serial.begin(115200);
  ICMReading.id = nodeId;
  const uint8_t emptyAddress[6] = {};
  if (memcmp(peerAddress, emptyAddress, sizeof(peerAddress)) == 0)
  {
    Serial.println("Set the receiver address in include/peer_config.h.");
    return;
  }

  Wire.begin();
  Wire.setClock(400000);
  Serial.println("Starting ICM");
  delay(10);

  // pinMode(13, OUTPUT);
  // adcValue = analogRead(analogPin);
  // buff = map(adcValue, 0, 4400, 0, 100) * 2;
  // ICMReading.data.battery = buff;
  // Serial.println(ICMReading.data.battery);
  if (!beginI2C(icm20948, icmSettings, number_i2c_addr, poss_addresses))
    return;
  struct timeval tv = {0, 0};
  settimeofday(&tv, NULL);
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  Serial.println(WiFi.macAddress());
  esp_wifi_set_channel(11, WIFI_SECOND_CHAN_NONE);
  //   Init ESP-NOW
  if (esp_now_init() != ESP_OK)
  {
    return;
  }
  memcpy(peerInfo.peer_addr, peerAddress, 6);
  // memset(&peerInfo, 0, sizeof(peerInfo));
  peerInfo.channel = 11;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK)
  {
    Serial.println("Failed to add peer");
    return;
  }
  uint8_t primary;
  wifi_second_chan_t second;
  esp_wifi_get_channel(&primary, &second);
  Serial.printf("Current channel: %d\n", primary);
  // Register peer
  // memcpy(peerInfo.peer_addr, peerAddress, 6);
  // peerInfo.encrypt = false;
  // Register for a callback function that will be called when data is received
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
  esp_now_register_send_cb(OnDataSent);
  nodeReady = true;
}

void loop()
{
  unsigned long currentMillis = millis();
  if (nodeReady && (currentMillis - previousMillis) >= interval)
  {
    previousMillis = currentMillis;
    icm20948.task();
    //

    getAccelData(icm20948, ICMReading.data.acc_s);
    getGyroData(icm20948, ICMReading.data.gyro_s);
    //  getMagData(icm20948, ICMReading.data.mag_s);
    getLinearAccelData(icm20948, ICMReading.data.lacc_s);
    /*if (incoming_mode == 6)
    {
      Serial.println("6");
      getQuat6Data(icm20948, ICMReading.data.quat);
    }
    else
    {*/
    // Serial.println("6");
    getQuat6Data(icm20948, ICMReading.data.quat);
    //getQuat9Data(icm20948, ICMReading.data.quat);
    //  }
    ICMReading.data.s_time = getTimeus();
    // Serial.printf("Now Time: %d us\r\n", ICMReading.data.s_time);
    Serial.printf("%lld\r\n", ICMReading.data.s_time);
    // Serial.print(ICMReading.data.quat[0],4);
    // Serial.print(",");
    // Serial.print(ICMReading.data.quat[1],4);
    // Serial.print(",");
    // Serial.print(ICMReading.data.quat[2],4);
    // Serial.print(",");
    // Serial.println(ICMReading.data.quat[3],4);
    //  Send message via ESP-NOW
    esp_err_t result = esp_now_send(peerAddress, (uint8_t *)&ICMReading, sizeof(ICMReading));
    // Serial.println(sizeof(ICMReading));
    if (result == ESP_OK)
    {
      // Serial.println("Ss");
    }
    else
    {
      // Serial.println("E");
    }
  }
}
