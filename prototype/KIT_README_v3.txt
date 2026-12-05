LIVING MAP - WRITER ON THE ENSIT 4WD ROBOT, v3 (Pi 4 + ESP32, TT motors, IMU, temperature)   21 Nov 2026
=========================================================================================================
Follow the guide "ENSIT robot: rewiring and full bring-up (v3)". This kit replaces writer_ensit_kit (v2)
and writer_hw_kit (Pi 3 + Pico). Your writer_robot package only gets one small patch (patches/).

KEY CHANGE FOR SAFETY: nothing is wired to the Raspberry Pi's 40 pins. The Pi only has USB cables
(ESP32, LiDAR, webcam) and its own power. The LCD, IMU and temperature sensor hang on the ESP32.

esp32/writer_base/          ESP32 firmware 2.0 (PlatformIO project; or Arduino IDE, see the guide)
  src/main.cpp                2 x L298N skid steer with motor-voltage limit (max_pwm), open loop or
                              LM393 slot sensors or quadrature encoders, MPU-6050 heading + tilt stop,
                              AHT10/AHT20 / BME280 / BMP280 / DHT11 / DHT22 temperature (auto-detected),
                              HC-SR04 forward stop, battery, I2C LCD, buzzer, headlight, servo (later),
                              watchdog, settings in flash (SET / GET / SAVE)
tools/                      copy to ~/tools on the Pi (esp32_test.py also runs on the laptop)
  esp32_test.py               13 tests + calibration (menu)
  make_udev_rules.sh          fixed names /dev/esp32 /dev/lidar /dev/webcam (/dev/robot_radio later)
  esp32_lcd_ip.py             shows the Pi's name + IP on the LCD at boot
  esp32-lcd-ip.service        runs it at every boot
writer_hw/                  ROS 2 package (Pi AND laptop)
  writer_hw/base_bridge.py    /cmd_vel -> ESP32; /odom (IMU heading), /imu/data_raw, /ultrasonic/front,
                              /environment/temperature, /environment/humidity, /writer/environment,
                              /battery, /writer/base_status; /writer/lcd, /writer/buzzer, /writer/headlight in
  writer_hw/status_lcd.py     what the LCD shows (state, battery, alerts, temperature, IP)
  writer_hw/env_events.py     heat events (and gas later) -> /writer/events + /writer/hazard
  writer_hw/radio_tx.py       (unchanged) beacon records -> robot radio (later)
  launch/robot.launch.py      Pi 4
  launch/laptop.launch.py     laptop (SLAM + explorer; drop/records off until the dropper is built)
  config/                     slam_real.yaml, explorer_real.yaml (edit the size numbers)
  urdf/writer_real.urdf.xacro frames incl. imu_link, lidar_link, camera_link, ultrasonic_link
patches/frontier_explorer_self_box.patch   lets explorer_real.yaml set self_box

Checked here: firmware compiles (Arduino-ESP32 2.0.9 + ESP32Encoder 5.0.0: 24 % flash, 7 % RAM);
BME280 maths identical to the RPi.bme280 driver; base_bridge odometry with IMU heading tested
(0.5 m arc + 90 deg turn ends at the right point); Python lint clean; URDF expands; patch applies.
NOT run on the robot yet: every test in the guide says what to change if it fails.
