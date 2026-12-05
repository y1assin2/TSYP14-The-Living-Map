# PCB — Radio Beacon

This folder contains the **PCB design and hardware documentation** for the radio beacons used in the project's resilient communication system.

## Context

In disaster response, underground exploration, and hazardous inspections, robots may operate without GPS or communication networks.

The system uses small **LoRa radio beacons** to store and relay critical mission information:

```text
Robot 1 → Beacon → Robot 2
```

A first robot can leave information at a location, allowing a second robot to retrieve it and continue the mission without starting from zero.

## PCB Role

The PCB provides the hardware platform for the beacon, including:

* The radio: RFM95W LoRa module (rev B), 3.3 V regulator, 3-5 V level shifter, antenna connector
* The microcontroller: an ESP32-C3 SuperMini wired to header JP3 (see Rev B below)
* Power: the VIN input; the LiPo and its TP4056 charger are wired to it (see Rev B below)

The beacon is designed to be **compact, low-power, and suitable for deployment in constrained environments**.

## Images

### PCB Size Reference

![20 mm coin reference](media/coin20mm.png)

### LoRa Module

![LoRa module](media/lora.png)

## Communication

The beacon uses **LoRa** for long-range, low-power communication. Beacon messages can contain information such as:

* Beacon ID
* Position
* Event type
* Severity / confidence
* Timestamp
* TTL

The PCB is part of the larger **autonomous robot resilient-communication system**.

## Rev B (4 Oct 2026): a beacon that works with the project

`pcb_lora/` is the open Adafruit RFM69HCW / RFM9x radio breakout imported into KiCad 9: 25.4 x 29.2 mm, 2 layers, AP2112K-3.3 regulator (Vin 3.3-5.5 V), 74HC4050 level shifter, uFL/SMA edge connector, 8.6 cm wire pad. Credit Adafruit (open-source hardware) when the board is shown.

### What changed in rev B

Rev A named the **RFM69HCW**, an FSK-only module that cannot speak LoRa, so it could not join the LMB2 network. The RFM95W (SX1276, LoRa, 868 MHz, up to +20 dBm) has the same 16-pad footprint and the same pinout, so **only labels changed, the copper did not**:

| file | change |
|---|---|
| `pcb_lora.kicad_pcb` | U1 value `RFM95W`; silkscreen `RFM95W 868MHz` (front and back) instead of `RFM69HCW Radio`; title block (rev B, Adafruit credit, host and power notes) |
| `pcb_lora.kicad_sch` | U1 value `RFM95W`; symbol description and drawing text `RFM95W / LORA 868 MHZ`; same title block |
| `pcb_lora-eagle-import.kicad_sym` | same description and drawing text, so "Update symbols from library" keeps them |

Open the project in KiCad 9 and run **Inspect > Design Rules Checker** once before ordering boards (the copper is Adafruit's and unchanged, but the check was not run here: no KiCad 9 in the build machine). Order the boards with the RFM95W-868 fitted, or solder it yourself.

### One beacon: parts

| part | qty | note |
|---|---|---|
| this board, RFM95W 868 MHz fitted | 1 | the radio |
| ESP32-C3 SuperMini | 1 | runs `firmware/beacon_node` |
| 1S LiPo 1000 mAh (with protection) | 1 | about 1.4 days with today's firmware, about 3 days with light sleep |
| TP4056 charger module with protection (USB-C) | 1 | charges the LiPo; OUT+ / OUT- feed the beacon |
| Schottky diode SS14 or 1N5817 | 1 | LiPo + to the SuperMini 5V pin (anode on LiPo +) |
| wire 8.6 cm (or uFL antenna) | 1 | quarter wave at 868 MHz; never transmit without it |

A CR2032 cannot power the beacon: it cannot deliver the transmit peaks (up to about 90 mA at +14 dBm). `coin20mm/` only sets the size target.

### Wiring

![wiring](media/wiring_rev_b.png)

| radio board JP3 | ESP32-C3 SuperMini | why |
|---|---|---|
| VIN | LiPo + (TP4056 OUT+) | the board's AP2112K makes the radio's 3.3 V |
| GND | GND, LiPo - (TP4056 OUT-) | common ground |
| EN | leave open | pulled up on the board: the radio stays on (a beacon must keep relaying) |
| G0 (DIO0) | GPIO10 | optional today: the firmware polls the radio; wire it for an interrupt-driven receive later |
| SCK | GPIO4 | SPI clock |
| MISO | GPIO5 | SPI data from the radio |
| MOSI | GPIO6 | SPI data to the radio |
| CS | GPIO7 | SPI chip select |
| RST | GPIO3 | radio reset |
| (G1-G5) | not connected | LoRa uses DIO0 only |
| SuperMini **5V** | LiPo + through the Schottky diode (anode on LiPo +) | the SuperMini's own regulator makes its 3.3 V; the diode stops USB 5 V from reaching the LiPo while you flash it, so USB and battery may be connected together |

GPIO 2, 8 and 9 are boot strap pins of the ESP32-C3: no radio line goes there. GPIO8 is the SuperMini's blue LED (lit when LOW): the firmware blinks it at every frame sent.

**Battery cut-off.** The SuperMini runs from LiPo minus the Schottky drop (about 0.25-0.35 V at 30 mA) minus its regulator's drop (about 40 mV): its 3.3 V rail is full above about 3.65 V on the LiPo, and the ESP32-C3 stays within its 3.0 V minimum down to about **3.4 V** on the LiPo, which still uses most of the cell's capacity. The radio is never the limit (the RFM95W runs from 1.8 V). For the last few percent: replace the Schottky with an ideal-diode chip (e.g. TI LM66100), or add the optional battery divider below and shut down at 3.4 V.

**Known, accepted:** R2 and R3 (100 k on the board) pull CS and RST up to VIN, i.e. to the LiPo (up to 4.2 V). While the ESP32-C3 boots, those two pins float and a few microamps flow into its input protection: outside the datasheet on paper, harmless in practice, and the firmware drives both lines as soon as it starts. Removing R2 and R3 avoids it, but then CS floats at boot.

**Pins in the firmware.** `bp_arduino.h` picks the pins above by itself when it is compiled for an ESP32-C3; any single pin can still be changed with `-DBP_PIN_xxx=n` (PlatformIO `build_flags`). The `beacon_c3` / `gateway_c3` envs also set `board_build.flash_mode = dio`, which some SuperMini boards need to boot.

### Flash and test

1. PlatformIO, in `beacon_net/firmware/beacon_node`: `pio run -e beacon_c3 -t upload` (default env), then `pio device monitor`.
   Arduino IDE: install "LoRa" by Sandeep Mistry, copy `beacon_net/lib/BeaconProto` to `~/Arduino/libraries/`, board **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled**. The pins above are chosen by themselves for an ESP32-C3 (`bp_arduino.h`); no edit needed.
2. The console must print `# LMB2 node ... beacon | radio ok | 868.1 MHz SF9 BW125k CR4/5`. `radio NOT FOUND` = check SCK/MISO/MOSI/CS/RST, GND and the LiPo on VIN.
3. Provision it over the same USB serial (115200): `KEY <32 hex>`, `TIME <unix>`, then `PROV {...}` (see the header of `beacon_node.ino`).
4. The gateways use the same hardware with `firmware/gateway_node` (`pio run -e gateway_c3 -t upload`).

Optional: a 100 k / 100 k divider from LiPo + to GPIO0 lets a later firmware report the battery voltage (not read today).
