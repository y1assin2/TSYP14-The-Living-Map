# Bill of materials

## 1. The prototype as built (Writer robot + one gateway)

| Part | Qty | Notes |
|---|---|---|
| 2-deck acrylic 4WD chassis with 4 TT gear motors and wheels | 1 | ENSIT robot, kept mechanics, rewired |
| L298N motor driver | 2 | one per side |
| Raspberry Pi 4 + case + SD card | 1 | Ubuntu Server 26.04, ROS 2 Lyrical |
| ESP32-WROOM-32 devkit + screw-terminal adapter | 1 | firmware 2.0 |
| YDLIDAR X2 | 1 | 360° LiDAR |
| MPU-6050 (GY-521) | 1 | IMU |
| USB webcam | 1 | 640 × 480 |
| HC-SR04 ultrasonic sensor | 1 | + 1 kΩ / 2 kΩ divider |
| 16 × 2 I2C LCD + 4-channel level shifter | 1 | |
| AHT20 / BME280 temperature sensor | 1 | optional |
| 3S LiPo 11.1 V 5000 mAh + XT60 + balance charger | 1 | motors and servo |
| USB-C power bank 5 V 3 A | 1 | Raspberry Pi |
| Buzzer, NPN transistor, resistors (10 kΩ, 47 kΩ, 1 kΩ, 2 kΩ), perfboard, WAGO connectors | — | |
| SG90 / MG90S servo + 5 V buck converter (Mini-360 / MP1584 / LM2596) + 470 µF capacitor | 1 | beacon dropper |
| PLA parts of the beacon dropper (8 prints) + M3 screws and nuts | 1 set | `prototype/beacon_dropper/README.txt` |
| ESP32 devkit + 433 MHz LoRa module (SX1278) + 17.3 cm wire | 1 | gateway gw1 |

## 2. The full system as planned in the Phase 1 report (two robots, twelve beacons, three gateways)

Tunisian dinars (TND), prices with tax from Tunisian shops; * = estimate. 1 USD = 2.9733 TND (4 Oct 2026).

| Item | Qty | Unit | Total | Price source |
|---|---|---|---|---|
| **Robots (× 2)** | | | | |
| Raspberry Pi 4, 4 GB (ROS 2 computer) | 2 | 278.0 | 556 | Jumia (price.tn) |
| RPLIDAR C1 2D LiDAR (imported, 69 USD) | 2 | 205.2 | 410 | DFRobot; local A1 559 TND |
| 4WD chassis | 2 | 42.0 | 84 | Souilah |
| gear motors with encoders (JGA25-370) | 4 | 40.0 | 160 | * |
| motor driver TB6612FNG | 2 | 10.0 | 20 | 2BTrading |
| IMU MPU-6050 | 2 | 10.0 | 20 | * |
| camera 5 MP + LED lights | 2 | 40.0 | 80 | * |
| battery: 3 × 18650 + BMS + 5 V converter | 2 | 70.0 | 140 | * (3S LiPo: 165 TND) |
| thermal camera AMG8833 (Writer) | 1 | 138.5 | 139 | 2BTrading |
| gas MQ-7 + MQ-4 (Writer) | 2 | 10.7 | 21 | 2BTrading |
| roof ToF VL53L1X (Writer) | 1 | 25.0 | 25 | * |
| servo, 3D-printed magazine and trapdoor (Writer) | 1 | 30.0 | 30 | * |
| treatment tool: fan + servo (Executor) | 1 | 20.0 | 20 | * |
| **Radios: 12 beacons, 3 gateways, 2 robots** | | | | |
| LoRa module RFM95W 868 MHz | 17 | 45.6 | 775 | 2BTrading |
| ESP32-C3 SuperMini | 17 | 12.0 | 204 | Seli |
| our PCB + regulator, level shifter, connector | 17 | 8.0 | 136 | * batch of 17 |
| 1S LiPo 1000 mAh + charger (beacons) | 12 | 18.0 | 216 | * |
| SX1280 ranging module (gateways + robots) | 5 | 23.8 | 119 | * 8 USD |
| GNSS module (portal gateway gw1) | 1 | 25.0 | 25 | * |
| antennas, cases, wiring; mock tunnel | 1 | 200.0 | 200 | * |
| **Total** | | | **≈ 3,380 TND** | (≈ 1,140 USD) |

The ONA runs on a team laptop with a phone for LTE; the satellite link stays simulated.

## 3. What a real mine deployment adds

ATEX Group I M2 (M1 with methane) / IECEx Mb certified robots, IP67 with wading depth, tracks or larger wheels, sealed LiFePO₄ batteries, intrinsically safe beacons (one at every junction and corner, magazine of 120 reloaded at the portal).
