# Board setup and offline checks

The mainboard and camera join the same 2.4 GHz Wi-Fi network. Copy [wifi_credentials.example.h](../firmware/wifi_credentials.example.h) into **each** sketch directory as `wifi_credentials.h` and enter the local network name and password. Both sketches include the header from their own directory.

| Sketch | Development configuration |
| --- | --- |
| [esp32bot](../firmware/esp32bot/esp32bot.ino) | Arduino-ESP32 3.3.12, ESP32S3 Dev Module, 16 MB flash, DIO 80 MHz, 3 MB application partition, PSRAM disabled, USB CDC on boot |
| [esp32cam](../firmware/esp32cam/esp32cam.ino) | Arduino-ESP32 3.3.12, AI Thinker ESP32-CAM with PSRAM |

The controller excerpts cover wheel output, odometry, front clearance and cross-car UWB fitting. The UWB module uses NumPy. In the public motor-output example, set `B_MOTOR_MAC` to the identifier of your own calibrated board before applying its board-specific trim.

From the repository root, run the host-side regression tests with Python 3 and the wheel-loop checks with a C++17 compiler.

```sh
python3 -m unittest discover -s controls/tests
c++ -std=c++17 firmware/tests/wheel_loop_test.cpp -o wheel-loop-test
./wheel-loop-test
```
