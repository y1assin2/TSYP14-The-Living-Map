# Prototype — the real Writer robot

The Writer of the Living Map, built on a two-deck 4WD acrylic chassis and rewired from scratch. The same explorer, beacon rules and SLAM settings as in the simulation run on it; only the hardware layer (`writer_hw` + ESP32 firmware) is specific to this robot.

**Full step-by-step guide (39 pages):** `../docs/03_hardware_guides/Writer_robot_bring-up_guide_v3_Pi4_ESP32_IMU.pdf`
**User manual (7 pages):** `../docs/04_user_manual/The_Living_Map_User_Manual.pdf`

---

## 1. Folder map

| Folder / file | What it is |
|---|---|
| `writer_hw/` | ROS 2 package, used on **both** machines. `robot.launch.py` (Pi 4): base bridge, LiDAR, camera, vision, LCD, events. `laptop.launch.py` (laptop): slam_toolbox, frontier explorer, beacon drop node, LMB2 records. |
| `esp32_writer_base/` | ESP32 firmware 2.0 (PlatformIO project in `src/`, Arduino IDE copy in `arduino_ide/`). |
| `tools/` | `esp32_test.py` (13 bench tests + calibration), `make_udev_rules.sh` (fixed USB names), `esp32_lcd_ip.py` + `esp32-lcd-ip.service` (Pi address on the LCD at boot). |
| `patches/` | `frontier_explorer_self_box.patch`: lets `explorer_real.yaml` set the robot's own LiDAR box. |
| `config_examples/` | `start_robot.sh` with our measured values, `esp32_settings.txt` (min/max power used). |
| `beacon_dropper/` | 3D-printed beacon dropper v1: STL (print-ready), STEP (CAD), `dropper.py` (CadQuery, every size is a parameter), `clearances.py`, pictures, README. |
| `robots_3d_v2/` | 3D-printed chassis design for both robots (Writer and Executor): STL, STEP assemblies, `build.py` (CadQuery), README. |
| `schematics/` | KiCad schematics of the robot electronics. |
| `archive/writer_hw_kit_pi3_pico/` | The first kit (Raspberry Pi 3 + Pico + TB6612), superseded by this one. |
| `KIT_README_v3.txt` | The kit's original README (what each file does). |

---

## 2. Hardware

| Part | Model | Notes |
|---|---|---|
| Chassis | 2-deck acrylic 4WD, 4 TT gear motors (3–6 V, no encoders) | skid steering |
| Motor drivers | 2 × L298N (one per side, ENA+ENB, IN1+IN3, IN2+IN4 joined) | 10 kΩ pull-down on ENA+ENB |
| Computer | Raspberry Pi 4 (case), Ubuntu Server 26.04, ROS 2 Lyrical | only USB cables, nothing on the 40 pins |
| Controller | ESP32-WROOM-32 devkit on a screw-terminal adapter | powered by USB from the Pi only |
| LiDAR | YDLIDAR X2 (360°) | `/scan` at 12 Hz |
| IMU | MPU-6050 (GY-521), on the I2C bus at 3V3 | gyro heading, tilt stop 35° |
| Camera | USB webcam, 640 × 480 | colour hazard markers |
| Distance | HC-SR04 ultrasonic, Echo through a 1 k / 2 k divider | forward stop (we use 200 mm) |
| Screen | 16 × 2 I2C LCD, through a 4-channel level shifter | the backpack pulls SDA/SCL to 5 V: never wire it directly |
| Temperature | AHT20 / BME280 / DHT (auto-detected) | heat events |
| Dropper | SG90 servo on its own 5 V buck converter, GPIO 5 | S 0 rest, S 180 drop |
| Power | 3S LiPo 11.1 V 5000 mAh, XT60 (no fuse, no switch: the plug is the emergency stop) | Pi on a USB-C power bank 5 V 3 A |

### ESP32 pin table

| ESP32 pin | Goes to |
|---|---|
| GPIO 25 / 26 / 27 | LEFT L298N: ENA+ENB / IN1+IN3 / IN2+IN4 |
| GPIO 13 / 18 / 19 | RIGHT L298N: ENA+ENB / IN1+IN3 / IN2+IN4 |
| GPIO 21 / 22 | I2C SDA / SCL: IMU, temperature sensor, level shifter LV1 / LV2 |
| GPIO 23 / 4 | HC-SR04 Trig / Echo (through the 1 k / 2 k divider) |
| GPIO 36 (VP) | battery divider middle (47 k / 10 k) |
| GPIO 14 / 15 | buzzer / headlight transistor bases (1 kΩ) |
| GPIO 5 | dropper servo signal |
| GPIO 32 / 33 | DHT data, or MQ-7 / MQ-4 gas (later) |
| 3V3 | IMU, temperature sensor, level shifter LV |
| VIN (5 V from USB) | level shifter HV, LCD VCC, HC-SR04 VCC, buzzer, headlight |
| GND | common ground with the LiPo − |
| never use | GPIO 0, 2, 12 (boot), 1, 3 (USB serial), 6–11 (flash) |

### Raspberry Pi USB ports (each cable taped with its port's colour)

| Port | Device | Fixed name (`make_udev_rules.sh`) |
|---|---|---|
| black USB 2, top | ESP32 | `/dev/esp32` |
| blue USB 3, top | LiDAR adapter | `/dev/lidar` |
| blue USB 3, bottom | webcam | `/dev/webcam` |
| black USB 2, bottom | free (robot radio later) | `/dev/robot_radio` |

---

## 3. Where each job runs

| Machine | Runs | Why |
|---|---|---|
| ESP32 | PWM to the L298N, ultrasonic stop, 0.5 s watchdog, tilt stop, IMU, battery, buzzer, servo, LCD, settings in flash | hard real time, whatever Linux is doing |
| Raspberry Pi 4 | `base_bridge` (`/cmd_vel` → ESP32, `/odom`, `/imu/data_raw`, `/writer/base_status`), YDLIDAR driver, `v4l2_camera`, vision detector, `status_lcd`, `env_events`, URDF | only the sensors and the bridge; a Pi 4 cannot run SLAM, explorer and vision at once |
| Laptop (Ubuntu VM, bridged) | slam_toolbox, frontier explorer, beacon drop node, LMB2 records, RViz, teleop | the heavy nodes |
| Windows laptop | Command Post dashboard, ONA, Arduino IDE | surface side |

Both machines: same Wi-Fi, same `ROS_DOMAIN_ID`, **clocks synchronised** (see 6.1).

---

## 4. Bring-up, in order

1. **Files** — build `writer_robot` (from `../living_map/writer_robot`) and `writer_hw` on the laptop; apply `patches/frontier_explorer_self_box.patch` once.
2. **Wiring** — strip the old wiring, lay out both decks, wire stage by stage (motor power, Pi power, L298N signals, ultrasonic, I2C bus, battery divider, buzzer), check with a multimeter, then first power with the ESP32 disconnected.
3. **ESP32, from Windows** — flash `esp32_writer_base`, then `py tools/esp32_test.py COMx`: 13 tests (link, motors, directions, minimum power, IMU, ultrasonic, battery, LCD, servo …).
4. **Pi 4** — Ubuntu Server 26.04 + ROS 2 Lyrical, build `writer_hw`, the YDLIDAR SDK and driver (Lyrical build fixes in the guide, Part 5.7).
5. **Pi on the robot** — USB cables in their taped ports, `bash ~/tools/make_udev_rules.sh`, `esp32_test.py` test 1 from the Pi, LCD address service, LiDAR alone, webcam alone.
6. **First drive** — `~/start_robot.sh` (copy `config_examples/start_robot.sh`), topic checks, teleop, then calibrations: heading (IMU), LiDAR direction, safety stops, distance (`max_tps`), turn (`wheel_separation`).
7. **Map and explore** — robot size in `explorer_real.yaml`, map by hand (`laptop.launch.py explore:=false` + teleop), then explore alone (`laptop.launch.py`), camera hazards, heat events.
8. **Dropper** — print, fit test, assemble, wire the servo on its own buck, test from Windows (`S 180` / `S 0`), mount, then `laptop.launch.py drop:=true magazine:=3 trail_gap:=5.0`.

Every step, with the expected result and what to do when it fails, is in the guide.

---

## 5. Our calibration values

| Setting | Value | Where |
|---|---|---|
| wheel_radius | 0.0325 m | `start_robot.sh` |
| track / wheelbase | 0.277 m / 0.18 m | `start_robot.sh` |
| body | 0.41 × 0.24 × 0.125 m | `start_robot.sh` |
| LiDAR position | x 0.13 m, z 0.13 m, yaw 0 | `start_robot.sh` |
| camera | x 0.18 m, z 0.15 m, hfov 1.05 rad | `start_robot.sh` |
| ultrasonic stop | 200 mm | `us_stop_mm:=200` |
| min_pwm / max_pwm | 25 % / 45 % | ESP32 (`config_examples/esp32_settings.txt`) |
| explorer | robot_radius 0.32, footprint 0.27, soft 0.47, v_max 0.12, w_max 0.5 | `writer_hw/config/explorer_real.yaml` |

`wheel_separation` must be recalibrated for turning on each floor (see 6.3).

---

## 6. Lessons learned (problems we met and how we fixed them)

### 6.1 Scans swing in RViz while the robot turns
Symptom: driving straight is fine, but on every turn the red scan rotates away from the walls; SLAM prints *"Message Filter dropping message … queue is full"* and RViz *"Lookup would require extrapolation into the past"*; the explorer then sees closed corridors and stops with *EXPLORATION COMPLETE* after 2 m.
Cause: the laptop VM's clock was about 1.8 s off the Pi's, so each scan was matched with a pose from 2 s earlier.
Fix: synchronise the clocks with chrony (laptop VM as server: `allow all`, `local stratum 10`; Pi: `server <VM IP> iburst`), check with `chronyc tracking`. Also keep the camera stream light while mapping and the hotspot close to the robot.

### 6.2 Scan mirrored
If an object front-left appears front-right in RViz (Fixed Frame `base_link`), flip the YDLIDAR `inverted` parameter: add `'inverted': False` (or `True`, the opposite of `X2.yaml`) to the `over` dictionary in `writer_hw/launch/robot.launch.py`. If it appears behind, set `lidar_yaw:=3.1416`.

### 6.3 The robot barely turns
A 4-wheel skid-steer robot needs far more power to turn than to drive straight. Raise `wheel_separation` (with the IMU it only scales the wheel effort on turns): turn with teleop at 0.5, read the real `w` in `/writer/base_status`, new = old × 0.5 ÷ w. If it still hums, `SET min_pwm 35`. Smooth floors help.

### 6.4 The robot is too fast to react
TT motors on 3S at the default minimum power (40 %) already run about 0.4 m/s. Lower `min_pwm` to the real dead band and `max_pwm` to 45, redo the distance calibration, keep `v_max` 0.12 and `w_max` 0.5.

### 6.5 Explorer says DONE at once
Two copies of `laptop.launch.py` (an old `explore:=false` still running) start two slam_toolbox nodes: *"Unable to start transition … current state active"*. Close every old launch first. Without an IMU, the start turn may also end early because the wheel estimate overestimates turns.

### 6.6 IMU not found
`SCAN` shows 0x68 but `STATUS` says `imu=none`: a clone chip with another WHO_AM_I. Firmware 2.0 here accepts any MPU-6xxx id. Unsoldered header pins on GY-521 boards are the other common cause. Keep the robot still for 2 s at every start (gyro calibration).

### 6.7 LCD killed the ESP32 boot
An I2C LCD wired directly pulls SDA/SCL to 5 V through its backpack and back-powers the ESP32 (boot loop). Always go through the level shifter (LV = 3V3, HV = 5 V).

### 6.8 ROS 2 Lyrical build fixes
Lyrical removed `ament_target_dependencies`: patch the driver's `CMakeLists.txt` to `target_link_libraries(... rclcpp::rclcpp ${pkg_TARGETS})`; build YDLidar-SDK with `-DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DBUILD_EXAMPLES=OFF`. The exact commands are in the guide, Part 5.7.

---

## 7. The gateway (real radio)

One real gateway today: a classic ESP32 devkit with a **433 MHz LoRa module (SX1278)** and a **17.3 cm wire antenna**, plugged by USB into the ONA laptop.

**Why 433 MHz and not 868 MHz (the band in the brief and in the simulation)?** The 433 MHz module is the one we could get. The firmware is the same; only `BP_LORA_FREQ_HZ` changes, through the `gateway_devkit_433` env. 433.05–434.79 MHz is a licence-free ISM band, the 868 MHz band has no published LoRa plan for Tunisia, and a lower frequency loses less over distance (about 6 dB less free-space loss than 868 MHz) and usually through rock. The cost is a longer antenna (17.3 cm instead of 8.6 cm), and every future beacon must use the same band. All the prototype changes and their reasons are in the main [`README.md` §6.1](../README.md#61-design-vs-prototype-what-changed-and-why).

```bash
cd ../living_map/beacon_net/firmware/gateway_node
pio run -e gateway_devkit_433 -t upload        # same firmware, BP_LORA_FREQ_HZ = 433175000
```

Then on Windows, in `living_map\ona`:

```bat
py -3 -m ona --serial gw1=COM5 --config my_site.json --command-post http://localhost:3000
```

With one gateway every record shows **1/3 (unconfirmed)**; the 2-of-3 vote needs gw2 and gw3. Every radio of the network must use the same frequency.

---

## 8. Executor mode (next step)

The Executor needs no new hardware: wheels, a LiDAR and a camera. The plan is to run the Executor core (`executor_core.py`, 27/27 missions in simulation) on this chassis after the Writer's run, with the same `writer_hw` base, the beacon records as its only input, and a fan as the treatment tool.

---

## 9. Daily use

**Start:** batteries charged → robot on its start mark → power bank on (Pi) → XT60 plugged (motors) → wait for the Pi's address on the LCD → `ssh` to the Pi → `~/start_robot.sh` (keep still 2 s) → LCD `READY` → laptop: `ros2 launch writer_hw laptop.launch.py` → `rviz2`.

**Stop:** Ctrl+C on the laptop, then on the Pi → `sudo poweroff` → wait until the green light stops (10 s) → unplug the XT60 → power bank off.
