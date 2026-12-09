# ICM-20948 IMU Sensor Nodes

Two firmware experiments for an ICM-20948 inertial measurement sensor.
The ESP32 streams time-stamped motion data wirelessly. The STM32G431
variant streams raw motion samples for the CAN bench setup.

## August 2024 CAN bring-up

Ali Saadatpour authored the FUM CARE IMU CAN bring-up guide dated 10 August 2024 (1403/05/20). It covers ESP32 serial flashing, a two-node CAN test setup and a Raspberry Pi-to-ESP32 bench check with both endpoints configured for 1 Mbit/s.

Pages 23–24 record a two-way test exchange. The Raspberry Pi sent a test message split across two Classical CAN frames. The ESP32 showed the received message in its serial monitor and returned a success message that the Pi received. This verifies communication for that setup. The recovered ESP-NOW and STM32 firmware variants below are separate source snapshots.

## ESP32 and ESP-NOW

The PlatformIO project targets esp32dev using the Arduino framework. It
polls the sensor over I2C and transmits accelerometer, gyroscope, linear
acceleration, six-axis quaternion, and a microsecond timestamp at a
nominal 10 ms cadence. A receiver can send a time configuration command
to set the node clock. The original implementation receives an axis-mode
setting and uses the six-axis quaternion path in the active code.

Copy esp32/include/peer_config.example.h to esp32/include/peer_config.h,
then set the receiver MAC and node ID. Install a compatible
Arduino-ICM20948 and InvenSense DMP integration in esp32/lib/ICM20948
from an authorized copy before running pio run from esp32. The receiver
and that vendor dependency are separate from this source.

## STM32G431 and CAN

The STM32CubeMX configuration is stm32/IMU_Nexa.ioc. Use STM32CubeIDE
and the matching STM32CubeG4 package and ICM_20948 I2C adapter when
building a local project with these sources. The archive's device-driver
and DMP sources are separate dependencies.

The app reads raw acceleration and angular velocity axes, encodes the
magnitudes and sign bits, and queues two CAN frames. It requests
bus-off recovery by stopping and restarting the peripheral. IMU_CAN_ID
is a compile-time identifier and defaults to the original bench value.
The archived controller is configured for Classic CAN while the transmit
header requests FD. Match the frame mode, identifier, and payload lengths
to the intended receiver before an end-to-end bench test.

The application files and target configurations were prepared and reviewed
without compiling the vendor-dependent projects or testing hardware.

## Recovered ESP32 Git history

The source archive `slave-time-fixed.rar` contains an original Git checkout. The four reachable commits record `yashashemi81` as the Git author. Ali Saadatpour identifies these changes as his work. The original author field is retained for comparison with the archive.

| Original commit | Author date | Subject |
| --- | --- | --- |
| `61426a57a74fbb7fa22562059c87c3ef30bda5bb` | 2024-10-06 | slave fixed |
| `f1ce0a4ea95e5374eec856783635a89dfc6b81f0` | 2024-10-17 | battery_imu |
| `b402447ecd30cb32bc8a4e4fea0a48ee4b041cec` | 2024-10-21 | 30mehr ok |
| `f1d3c0e9ae54b61693265d35c43609dda6d22ce9` | 2024-10-22 | battery |

The original Git objects remain in the source archive. The portfolio checkout contains the reviewed firmware snapshot and uses a local peer configuration.
