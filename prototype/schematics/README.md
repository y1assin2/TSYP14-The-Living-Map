# Schematics (KiCad 9)

Early design schematics, drawn before we moved to the 4WD chassis. They show the first concept of the robot electronics:

| File | Content |
|---|---|
| `UGV_AI_Robot_integrated.kicad_sch` | "Autonomous AI UGV – integrated system": Raspberry Pi 4B, RPLIDAR A1M8, camera module 3, RFM95W LoRa, PCA9685 servo driver, INA219 power monitors |
| `tsyp.kicad_sch` | power and drive concept: ESP32-DevKitC, BTS7960 motor drivers, PCA9685, INA219, batteries |
| `tsyp_ras_circuit_commande.kicad_sch` | control link: Raspberry Pi 4 ↔ ESP32-DevKitC |

**The robot as built today** uses the wiring in `../README.md` (ESP32 pin table) and in the bring-up guide, Part 3: ESP32 + 2 × L298N, YDLIDAR X2, MPU-6050, HC-SR04, I2C LCD through a level shifter, nothing on the Pi's pins.

The beacon / gateway radio board (ESP32-C3 + RFM95W, rev B) is in `../../living_map/beacon_net/pcb/`.
