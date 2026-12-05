# The Living Map — spatial memory for emergency robots

**TSYP14 Technical Challenge · IEEE RAS × IEEE AESS (Tunisia Section) · Environment: underground mine (Gafsa phosphate basin)**

A first robot, the **Writer**, explores a mine that nobody can see into. It maps the galleries with its LiDAR, looks for dangers and victims, and leaves the map behind it as a chain of small **radio beacons**. Each beacon holds one signed 44-byte record: what is there, where it is in GPS, how sure we are, and which beacon leads back to the exit.

Outside the mine, three **gateways** listen to the beacons. The **ONA** (Outside Network Area) checks every signature, votes 2-of-3, turns map coordinates into GPS and forwards everything to the **Command Post**, a live web dashboard. From there the operator sends a signed mission to the second robot, the **Executor**. It enters knowing nothing but the beacon frames, follows them to the trapped miner and the dangers, treats them, and comes back out.

> The first one in is a robot. The first thing rescuers see is a map.

![The idea: two robots and a map that lives in the mine](docs/media/system_overview.jpg)

---

## Contents

1. [What is in this repository](#1-what-is-in-this-repository)
2. [How the system works](#2-how-the-system-works)
3. [Key results](#3-key-results)
4. [Quick start](#4-quick-start)
5. [The components](#5-the-components)
6. [The physical prototype](#6-the-physical-prototype) · [6.1 What changed and why](#61-design-vs-prototype-what-changed-and-why)
7. [Tests](#7-tests)
8. [What is real and what is simulated](#8-what-is-real-and-what-is-simulated)
9. [Documents](#9-documents)
10. [Roadmap](#10-roadmap)
11. [Safety](#11-safety)
12. [Credits and licence](#12-credits-and-licence)

---

## 1. What is in this repository

```
.
├── README.md                     this file
├── LICENSE                       MIT
├── living_map/                   ALL THE SOFTWARE of the system (simulation + network + dashboard)
│   ├── START_HERE.md             5-minute orientation, then the order to run things
│   ├── COMMANDS.txt              every command of the guide, one per line, by section
│   ├── writer_robot/             ROS 2 package: Writer explorer + Executor + Gazebo worlds + 2D simulators + tests
│   ├── beacon_net/               LMB2 beacon protocol: C library, beacon/gateway firmware, network simulator, PCB, Python codec
│   ├── ona/                      Outside Network Area: gateway vote, GPS frames, robot tracking, store-and-forward, uplink
│   ├── command_post/             Node.js live dashboard (Express + Socket.io + Leaflet) (mine plan, pins, votes, mission dispatch)
│   └── docs/                     the three guides: Living Map Guide, Architecture, Gafsa Mine Case
├── prototype/                    THE REAL ROBOT (Writer on a 4WD chassis)
│   ├── README.md                 hardware, wiring, bring-up summary, calibration, lessons learned
│   ├── writer_hw/                ROS 2 package for the real robot (Pi 4 side + laptop side)
│   ├── esp32_writer_base/        ESP32 firmware 2.0: motors, safety stops, IMU, sensors, LCD, servo
│   ├── tools/                    ESP32 test menu, fixed USB names (udev), LCD IP service
│   ├── patches/                  one patch for writer_robot (self_box from the YAML)
│   ├── config_examples/          start_robot.sh with our measured values, explorer settings
│   ├── beacon_dropper/           3D-printed beacon dropper v1: STL, STEP, CadQuery source, pictures
│   ├── robots_3d_v2/             3D-printed chassis design for both robots (STL, STEP, CadQuery)
│   ├── schematics/               KiCad schematics of the robot electronics
│   └── archive/                  the earlier Pi 3 + Pico kit (superseded)
└── docs/                         EVERY DOCUMENT of the project
    ├── 00_challenge/             the official challenge brief
    ├── 01_phase1_report/         Phase 1 technical report (submitted PDF + LaTeX source)
    ├── 02_system_guides/         all commands in one file (the PDF guides are in living_map/docs/)
    ├── 03_hardware_guides/       robot bring-up guide v3, ONA gateways guide, older guides
    ├── 04_user_manual/           the user manual (7 pages) and its line drawings
    ├── 05_pitch/                 5-minute pitch (3D HTML deck + PowerPoint), speaker script, editorial deck
    ├── 06_project_management/    Phase 2 roadmap, full project recap
    ├── BOM.md                    bill of materials: planned system and the prototype as built
    └── media/                    pictures used in this README
```

Each folder has its own README with the details.

---

## 2. How the system works

```mermaid
flowchart LR
    subgraph INSIDE["Inside the mine (no GPS, no phone network)"]
        W["Writer robot<br/>LiDAR SLAM + camera + sensors<br/>explores, drops beacons"]
        B["Beacons (LoRa)<br/>one signed 44-byte record each<br/>gossip: copies of the neighbours"]
        E["Executor robot<br/>follows the beacon tree<br/>treats victims and dangers"]
        W -- drops --> B
        B -- records --> E
    end
    subgraph ONA["ONA — Outside Network Area"]
        G["3 gateways<br/>outside the portal"]
        V["vote 2-of-3, HMAC re-check<br/>map → GPS, queue, uplink"]
        G --> V
    end
    CP["Command Post<br/>live web dashboard"]
    B -- LoRa --> G
    V -- LTE / satellite --> CP
    CP -- signed MISSION frame --> V
    V -- via the gateways --> E
```

**All traffic between inside and outside goes through the ONA.** No robot ever talks to the Command Post directly.

| Step | What happens | Where in the code |
|---|---|---|
| 1. Explore | The Writer turns once so SLAM gets a first map, then drives to the frontier between known and unknown space (Dijkstra on the SLAM map, pure pursuit). It backs off and re-plans when blocked. | `living_map/writer_robot/writer_robot/explorer_core.py` (`EXPLORER.md`) |
| 2. Sense | Camera hazard detection, mine sensors (CO, NO₂, H₂S, CH₄, O₂, radon, gamma), thermal search of areas. | `vision_event_detector.py`, `mine_site.py` |
| 3. Drop | EXIT first at the portal, then a beacon at every turn over 35°, every 2.5 m, and at every danger. Each beacon points to the previous one: a tree rooted at the EXIT. | `beacon_drop_node.py`, `beacon_graph.py` |
| 4. Remember | LMB2 frames: 6 B header + 30 B signed record + 8 B HMAC-SHA256/64. Beacons gossip (own announce, reactive relay, anti-entropy, pull) inside a 1 % duty budget. | `living_map/beacon_net/` (`ARCHITECTURE.md`) |
| 5. Vote | Three gateways outside the mine; the ONA re-checks every HMAC and confirms a record only when 2 of 3 gateways heard identical signed bytes. A lying gateway is quarantined. | `living_map/ona/` (`ONA.md`) |
| 6. Show | The Command Post shows every danger with its confidence fading by half-life, the route to the exit, the vote badges and lost beacons. | `living_map/command_post/` |
| 7. Act | The Executor verifies every record, rebuilds the beacon tree and follows the next hops to each target (victims first), planning each leg with A* on its own LiDAR map. | `executor_core.py` (`EXECUTOR.md`) |

The full design is in `living_map/docs/2_Living_Map_Architecture.pdf` and `living_map/beacon_net/ARCHITECTURE.md`.

---

## 3. Key results

All figures come from tests that can be re-run (section 7) or from the robot itself.

| Result | Value |
|---|---|
| Writer in the Gafsa mine panel (simulation) | explored and back home in **7.2 min**, **185 m** driven, **75 beacons** dropped |
| Executor in the same mine | miner reached in **1.3 min**, **5/5 targets** treated, **115 m**, done in **3.8 min** |
| One beacon record | **44 bytes**, one LoRa frame, **288 ms** on air at SF9 |
| Record delivery to the gateways (75 beacons) | **6–7 s**, duty cycle **0.9 %** |
| Automated checks | **293 / 293** pass (section 7) |
| Missions in the simulator | **27 / 27**, including a misaligned map, late records, a falling slab |
| Real robot | Pi 4 + ROS 2 Lyrical + ESP32, YDLIDAR X2 at 12 Hz, MPU-6050 heading, beacon dropper |

---

## 4. Quick start

The guides and scripts expect the software at `~/living_map` (Linux) or `C:\tsyp\living_map` (Windows). After cloning, copy or link it there:

```bash
git clone <this repository> tsyp14-living-map && ln -s "$PWD/tsyp14-living-map/living_map" ~/living_map
```

### 4.1 Without ROS (Windows or Linux, 2 minutes)

```bash
cd living_map/writer_robot
pip install numpy matplotlib opencv-python
python3 tools/sim_mission.py --world worlds/gafsa_mine.world --png /tmp/mine.png    # Writer then Executor in the mine
python3 tools/run_tests.py                                                          # 21 Writer runs, PASS/FAIL
```

On Windows, double-click `living_map/writer_robot/windows/sim_mission_mine.bat`.

### 4.2 The Command Post and the ONA (Windows)

```bat
living_map\beacon_net\windows\run_dashboard_mine_demo.bat     :: dashboard + the mine mission replayed
:: open http://localhost:3000
living_map\ona\windows\run_ona_mine.bat                       :: the real ONA (window 1)
living_map\ona\windows\simulate_mine.bat                      :: the mine mission as 3 gateways hear it (window 2)
```

### 4.3 Gazebo (Ubuntu 26.04 + ROS 2 Lyrical)

```bash
bash living_map/writer_robot/install.sh                       # builds ~/writer_robot_ws
~/writer_robot_ws/run_explorer.sh mine headless ona          # the Writer in the Gafsa mine, through the ONA
~/writer_robot_ws/run_executor.sh headless ona               # then the Executor, briefed from the dashboard
```

The complete, ordered list of commands is `living_map/COMMANDS.txt` (and `docs/02_system_guides/ALL_COMMANDS.txt`). The step-by-step guide is `living_map/docs/1_Living_Map_Guide.pdf`.

### 4.4 The real robot

See [`prototype/README.md`](prototype/README.md). In short:

```bash
# Raspberry Pi 4 (on the robot)
~/start_robot.sh                                              # robot.launch.py with the measured values
# Laptop (Ubuntu VM, same Wi-Fi, same ROS_DOMAIN_ID)
ros2 launch writer_hw laptop.launch.py drop:=true magazine:=3 trail_gap:=5.0
rviz2                                                         # Fixed Frame: map
```

---

## 5. The components

### Writer robot — explore, sense, drop
- Frontier exploration with three kinds of target: LiDAR frontiers, small obstacles the camera has not inspected, floor the camera has not seen.
- Dijkstra once from the robot gives the true cost to every candidate on an inflated map; pure pursuit follows the path; sharp corners are turned on the spot.
- RECOVER after 12 s without progress (back up 0.3 m, re-plan); a goal that fails twice is dropped.
- One pure-Python core (`explorer_core.py`) runs in the 2D simulator, in Gazebo and on the real robot, so it is tested without ROS.
- Details: `living_map/writer_robot/EXPLORER.md`.

### Beacons — LMB2 protocol
- **Frame (44 B):** header 6 B (type 0x21, network, relay, hops; rewritten per hop) · record 30 B signed (origin, version, kind, flags, lat/lon × 10⁷, error, severity, confidence, next id/distance/bearing, time, TTL, half-life) · MAC 8 B (HMAC-SHA256 under the mission key, cut to 64 bits).
- **Gossip:** own announce every 96 s round at SF9 (60 % of the 1 % duty budget, ±20 % jitter); reactive relay; anti-entropy; signed pull digests from gateways. Each beacon caches 48 records.
- One C library (`beacon_net/lib/BeaconProto`) runs on the beacons, the gateways and the network simulator `bpsim`; the Python codec produces identical bytes.
- Radio: LoRa SF9 / 125 kHz / CR 4/5, sync word 0x12; 868.1 MHz in the design, **433.175 MHz on the prototype gateway** (PlatformIO env `gateway_devkit_433`) — why: [§6.1](#61-design-vs-prototype-what-changed-and-why).
- Hardware: ESP32-C3 SuperMini + RFM95W on our board (`beacon_net/pcb`), 8.6 cm wire antenna (17.3 cm at 433 MHz).
- Details: `living_map/beacon_net/ARCHITECTURE.md`, `README.md`.

### ONA — Outside Network Area
- Three gateways outside the mine. Vote: **CONFIRMED** when 2 or 3 gateways heard identical signed bytes; **unconfirmed** (1/3) after 4 s; **CONFLICT** when two signed versions have no majority for 10 s; **quarantine** for a gateway relaying 3 bad frames or outvoted 3 times.
- Geodesy: WGS84 ⇄ ECEF ⇄ ENU around the portal anchor (34.3159 N, 8.4184 E); map frame aligned by the anchor and yaw.
- Store-and-forward queue (SQLite), priorities, LTE uplink with satellite fallback (simulated), mission dispatch (signed MISSION frame 0x24, repeated until the Executor's ACK).
- Robot tracking from two-way time of flight (simulation; needs SX1280/UWB radios).
- Details: `living_map/ona/ONA.md`, `docs/03_hardware_guides/ONA_gateways_how_they_work_and_how_to_build_them.pdf`.

### Command Post
- Node.js server (Express + Socket.io, Leaflet map), live in any browser on `http://localhost:3000`.
- Mine plan as the map, pins by kind with confidence fading by half-life, route to the exit, error circle, vote badges, gateway chips, LOST? rings, searched areas, resources layer.
- Mission planner: select targets → Dispatch mission → "✓ acknowledged"; Call back sends a signed ABORT.
- Details: `living_map/command_post/README.md`.

### Executor robot — follow and treat
- Listens, verifies every HMAC, waits until the EXIT is known and no new beacon arrived for 2 s, then builds the tree.
- Targets: dangers and victims not retracted and still at confidence ≥ 0.15; victims first; resources only when briefed.
- Route = the tree path (up the next hops to the common beacon, then down); each leg planned with A* on its own LiDAR map.
- APPROACH to 0.8 m (victim) or 1.6 m (danger), TREAT facing the target, keep-out 1.2 m around every danger, RETURN by following *next*.
- Details: `living_map/writer_robot/EXECUTOR.md`.

---

## 6. The physical prototype

![The real Writer](docs/media/prototype_writer.jpg)

| Part | What we use |
|---|---|
| Computer | Raspberry Pi 4, Ubuntu Server 26.04, ROS 2 Lyrical (USB cables only, nothing on the 40 pins) |
| Real-time controller | ESP32-WROOM devkit, firmware 2.0 (`prototype/esp32_writer_base`) |
| Drive | 4 TT gear motors (no encoders), 2 × L298N, skid steering, `max_pwm` limited for 6 V motors on 3S |
| LiDAR | YDLIDAR X2, 360°, `/scan` at 12 Hz |
| Heading | MPU-6050 IMU (gyro heading + tilt stop) |
| Camera | USB webcam 640 × 480 (colour hazard markers) |
| Safety | HC-SR04 forward stop, 0.5 s watchdog, tilt stop, battery alarm, XT60 as the emergency disconnect |
| Power | 3S LiPo 11.1 V 5000 mAh (motors, servo); USB-C power bank 5 V 3 A (Pi) |
| Beacon dropper | 3D-printed, 3 pods, SG90 servo on a scotch-yoke crank (`prototype/beacon_dropper`) |
| Gateway | ESP32 + 433 MHz LoRa module (SX1278), USB to the ONA laptop |

Everything about building, wiring, calibrating and running it is in [`prototype/README.md`](prototype/README.md), the bring-up guide `docs/03_hardware_guides/Writer_robot_bring-up_guide_v3_Pi4_ESP32_IMU.pdf` and the user manual `docs/04_user_manual/The_Living_Map_User_Manual.pdf`.

### 6.1 Design vs prototype: what changed and why

The Phase 1 design and the simulation stay the reference. The prototype differs where the parts we actually have differ; each change is listed here with its reason and what it costs us.

| # | Design (Phase 1 / simulation) | Prototype | Why | Cost, and how we cover it |
|---|---|---|---|---|
| 1 | LoRa at **868.1 MHz** (RFM95W / SX1276), as in the brief | LoRa at **433.175 MHz** (SX1278 module) | The 433 MHz module is the one we could get. LMB2 does not depend on the band: only `BP_LORA_FREQ_HZ` changes (PlatformIO env `gateway_devkit_433`); spreading factor, bandwidth, frames, signatures and tests are identical. 433.05–434.79 MHz is a licence-free ISM band in our region, while the brief's 868 MHz band has no published LoRa plan for Tunisia ([`ARCHITECTURE.md` §5](living_map/beacon_net/ARCHITECTURE.md)), so a field deployment has to confirm the band with the regulator (ANF) in any case. A lower frequency also loses less: about 6 dB less free-space loss than 868 MHz over the same distance, and usually less through rock. | Longer antenna: 17.3 cm quarter-wave wire instead of 8.6 cm. Every radio of one network must share the band, so the beacons we build next use 433 MHz modules too (or everything moves back to 868 MHz with no code change). |
| 2 | **Three** gateways and a 2-of-3 vote | **One** real gateway (gw1) | We have one LoRa module so far, and we use it as the gateway. | With one gateway every record honestly shows **1/3 (unconfirmed)**. The vote, quarantine and conflict logic run with three gateways in simulation, on the same code (70 ONA + 20 zone checks). |
| 3 | Our own build: Raspberry Pi 3 + Pico + TB6612 + wheel encoders + RPLIDAR (kit kept in `prototype/archive/`) | The **ENSIT 4WD robot**: Raspberry Pi 4 + ESP32 + 2 × L298N + TT motors | The ENSIT robot was available with a chassis, a Pi 4, an ESP32 and a LiDAR already on it, so we kept its mechanics and rewired it. The Pi 4 also has more CPU and RAM than a Pi 3 for ROS 2. The first kit was never run on hardware. | New ESP32 firmware (2.0) replaces the Pico code; the ROS topics stayed the same, so the Writer software only needed one small patch (`prototype/patches/`). |
| 4 | RPLIDAR (C1 planned) | **YDLIDAR X2** | It came with the robot. | Different ROS driver (`ydlidar_ros2_driver`, chosen with `lidar_model`); its scan is mirrored, fixed with the driver's `inverted` setting (see `prototype/README.md` §6.2). |
| 5 | Wheel encoders for odometry | **No encoders** (TT motors) + **MPU-6050** gyro for heading | The robot's TT motors have no encoders. | Distance is estimated open loop and calibrated; the gyro gives the heading; SLAM scan matching corrects the position. Without the IMU, turns were over-estimated and the explorer stopped early, which is why we added it. |
| 6 | `v_max` 0.20 m/s | `v_max` **0.12 m/s**, `w_max` 0.5 rad/s, motor power capped (`max_pwm` 45 %) | The TT motors are rated 6 V and run on an 11.1 V 3S LiPo; at the default limits the robot ran at about 0.4 m/s and hit walls before the explorer could react. | Slower missions; safer and more accurate mapping. |
| 7 | Hazards sensed by gas sensors (MQ-7 / MQ-4) and the camera | Hazards shown as **coloured markers** seen by the camera; temperature and humidity sensor on the ESP32 | A demo room has no real gas, roof fall or victim; markers show detection safely and repeatably. | Gas inputs remain in the firmware (GPIO 32/33) for later sensors. |
| 8 | Dropped pods are **radio beacons** | Dropped pods are **markers** (no radio inside yet) | Our only LoRa module is the gateway. | The dropper is real and the Writer creates the same records; the beacon firmware and PCB are designed and run in simulation with the same C code. |
| 9 | A second robot, the **Executor** | Same chassis, second role; **simulation** for now | We have one robot, and the Executor needs no extra hardware (base, LiDAR, camera). | Its 27 mission tests pass in simulation; running it on the real chassis is the next step (§10). |
| 10 | — | **Nothing on the Pi's 40 pins**: the Pi only has USB cables (ESP32, LiDAR, webcam); the LCD runs from the ESP32 through a level shifter | To protect the Pi 4: a wiring mistake can only reach the cheap ESP32. A 5 V LCD wired directly to the ESP32 already caused a boot loop once. | Slightly more cabling and a USB power bank for the Pi. |

---

## 7. Tests

| Suite | What it checks | Result | Command |
|---|---|---|---|
| Writer runs | 2D simulator, 4 maps incl. 3 Gafsa seeds: no collision, ≥ 0.9 m from dangers once seen, complete, back home | 21 / 21 | `python3 tools/run_tests.py` |
| Missions | Writer then Executor: misaligned map, late records, falling slab, briefings, 6 in the mine | 27 / 27 | `python3 tools/run_mission_tests.py` |
| ROS nodes | the real node files on a ROS stand-in, QoS pairs checked | 71 / 71 | `python3 tools/test_nodes.py` |
| Beacon graph | tree rules: no wall crossing, no duplicates, routes | 21 / 21 | `python3 tools/test_beacon_graph.py` |
| Robots + ONA | briefing → the Executor treats exactly the briefed targets, in order | 18 / 18 | `python3 tools/test_ona_link.py` |
| ONA | frames, geodesy, filters, spheres, vote, queue, links | 70 / 70 | `python3 tests/test_ona.py` |
| Zone missions | lying gateway, forged victim, crushed beacon, SLAM slip, gateway down | 20 / 20 | `python3 tests/test_zone.py` |
| Codec cross-check | ONA = beacons' Python = C firmware, 600 random records | 3 / 3 | `python3 tests/test_vs_beaconnet.py` |
| LMB2 stress | network scenarios up to 38 beacons, heavy rubble, attacker, SF7–SF12 | 42 / 42 | `make -C beacon_net/host matrix` |
| Prototype bench | ESP32 test menu (13 tests), `/scan` 12 Hz, webcam, wheels, IMU | on the robot | `python3 prototype/tools/esp32_test.py` |

Robot tests run from `living_map/writer_robot`; ONA tests from `living_map/ona`. On Windows: `living_map/writer_robot/windows/run_all_tests.bat`, `living_map/ona/windows/run_tests.bat`, `living_map/beacon_net/windows/run_tests.bat`. Saved reports are in `living_map/writer_robot/test_reports/`.

---

## 8. What is real and what is simulated

We keep this table honest; the jury will ask.

| Part | Status |
|---|---|
| Writer explorer, beacon rules, Executor, ONA, Command Post | Complete in simulation (2D + Gazebo), 293 checks |
| Writer on real hardware | Built: drives, maps with SLAM, IMU heading, safety stops, LCD, dropper mechanism |
| Beacon dropper | Built (3D-printed); pods are markers on the prototype |
| Radio beacons | Firmware and PCB designed, simulated with the same C code; not yet built as pods |
| Gateways | One real gateway (ESP32 + 433 MHz SX1278); the 2-of-3 vote runs with three in simulation; with one gateway records show 1/3 |
| Executor on real hardware | Runs in simulation; it needs no new hardware and is planned on the Writer's chassis |
| Time-of-flight robot tracking | Simulation only (needs SX1280 or UWB radios) |
| LTE / satellite uplink | Simulated |
| ATEX / IP67 | Not on the prototype (a real mine needs ATEX Group I M2 and IP67) |

---

## 9. Documents

| Document | Where |
|---|---|
| Challenge brief | `docs/00_challenge/TSYP14_challenge_brief.pdf` |
| Phase 1 technical report (submitted) + LaTeX source | `docs/01_phase1_report/` |
| Living Map Guide (how to install and run everything) | `living_map/docs/1_Living_Map_Guide.pdf` |
| Architecture | `living_map/docs/2_Living_Map_Architecture.pdf` |
| Gafsa mine case | `living_map/docs/3_Gafsa_Mine_Case.pdf` |
| All commands | `living_map/COMMANDS.txt` |
| Robot bring-up guide v3 (Pi 4 + ESP32 + IMU, 39 pages) | `docs/03_hardware_guides/` |
| ONA gateways: how they work, how to build them | `docs/03_hardware_guides/` |
| User manual (7 pages) | `docs/04_user_manual/The_Living_Map_User_Manual.pdf` |
| 5-minute pitch (3D HTML, PowerPoint) and script | `docs/05_pitch/` |
| Bill of materials | `docs/BOM.md` |
| Phase 2 roadmap | `docs/06_project_management/` |

---

## 10. Roadmap

- Run the Executor core on the real chassis (same robot, second role).
- Build radio beacons in the 3D-printed pods (ESP32-C3 + LoRa), and two more gateways for the real 2-of-3 vote.
- Move every radio of the prototype to the same band (433 MHz today on the gateway).
- Ranging radios (SX1280 / UWB) for real time-of-flight tracking.
- Real mine requirements: ATEX Group I M2 (M1 with methane), IECEx Mb, IP67, sealed LiFePO₄ batteries, tracks or larger wheels, intrinsically safe beacons.

---

## 11. Safety

- The robot's motor battery has no fuse: **unplug the XT60 before touching any wire**.
- Nothing is ever connected to the Raspberry Pi's 40 pins; the Pi only has USB cables and its own power bank.
- Charge LiPo batteries with their own charger, on a non-flammable surface, never unattended.
- This prototype is for test areas only. It is not certified for explosive atmospheres.

---

## 12. Credits and licence

- Code and documents: MIT licence (see `LICENSE`), except third-party parts below.
- Third-party software used: ROS 2, slam_toolbox, ydlidar_ros2_driver and YDLidar-SDK, v4l2_camera, teleop_twist_keyboard, sandeepmistry/LoRa (Arduino), ESP32Encoder, Express, Socket.io and Leaflet (Node.js dashboard), Three.js (in the 3D pitch deck), CadQuery (3D parts).
- `living_map/ona/galeria_original/` keeps a team member's first ONA prototypes, from which the current ONA grew.
- Map anchor and mine facts: see the references of `living_map/docs/3_Gafsa_Mine_Case.pdf` and the Phase 1 report.
