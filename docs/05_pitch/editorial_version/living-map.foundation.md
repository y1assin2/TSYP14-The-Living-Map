# The Living Map

**Governing idea.** A mine rescue can start from a map the robots leave inside the mine, instead of from rescuers walking in blind.

**Audience and occasion.** The TSYP14 IEEE RAS × AESS jury at the Phase 2 final: engineers who read the Phase 1 report, a 5-minute pitch in English, then 2 minutes of questions and a live demonstration of the Writer robot. Afterwards they score the prototype, the pitch, the solution, the technologies and the architecture.

## Narrative spine

The deck opens on the gap: in an old Gafsa mine, rescuers have no map and no signal. It then shows the one idea that closes it (robots write a map into the mine itself) and follows a single record through the system, in the order it travels: the Writer makes it, a beacon keeps it, the gateways vote on it, the Command Post turns it into a mission, and the Executor acts on it. Only then does it show that the Writer exists as hardware, how much of the system is tested, and what still stands between it and a real mine, so the close asks for the one step that removes the largest remaining risk.

## Selections

| Layer | This deck uses | Catalogue |
| :--- | :--- | :--- |
| Archetypes | A-11, A-03, A-10, A-05, A-07, A-06, A-08, A-12, A-14 | DESIGN-SYSTEM §3.2 |
| Disclosure | Tier two on slides 4, 5, 8, 10, 13 and 14: how a figure was produced (derivation), what a figure covers (scope), and what a claim needs (condition). Every bottom line reads with all panels closed. | DESIGN-SYSTEM §5.3 |
| Motion | Rise on entry. Two licensed long motions, both `illustration`: the Writer replay (slide 4) and the Executor replay (slide 10) play the recorded trajectories, so the motion encodes elapsed mission time. Current (dashed, looping) on the data paths of slides 3 and 9, encoding the direction records travel. | DESIGN-SYSTEM §5.2 |
| Visuals | Inline SVG only: system architecture (3), replay map of the mine panel (4, 10), byte map (5), before/after network (6), decay curves (7), gateway vote (8), dispatch flow with an LTE/satellite branch (9), annotated top view of the robot (11), dropper mechanism (12). | DESIGN-SYSTEM §4 |

**Deck length, recorded reason (DS-082).** 15 slides, past the default 12: the brief scores five separate areas (prototype, solution, technologies, architecture, pitch), and the record's path through five components is the argument, so each component keeps one slide.

## Quality bar — additions only

- Every timing and distance on the replay slides comes from `replay`, never from memory or from the older Phase 1 runs.
- Nothing in the deck says the team is anonymous or not; the team name appears once, on the title slide, as the user asked.
- No glow, no gradient headline, no dark neon look: the user asked that the deck not read as machine-made.

## Sources and the figure ledger

Read from the project sources.

| Slug | Source | What it carries |
| :--- | :--- | :--- |
| phase1-report | Phase 1 technical report | The site, the test totals, the hardware budget |
| gafsa-mine | Gafsa mine case | Mine dangers, alarm levels, mine radio model, real-mine requirements |
| replay | Gafsa mine replay | Writer and Executor timings, distances, beacon counts |
| explorer | Writer explorer (EXPLORER.md) | Planner, keep-out zone, retreat rule, beacon rules |
| lmb2 | Beacon network architecture (LMB2) | The 44-byte record, radio settings, gossip, aging, loss detection |
| ona | Outside network area (ONA.md) | The 2-of-3 vote, GPS translation, store and forward, the MISSION frame |
| executor | Executor robot (EXECUTOR.md) | What the Executor knows, how it routes, standoff distances |
| bench | Prototype bench record | Pi, ESP32, LiDAR rate, motors, safety stops |
| dropper | Beacon dropper v1 | Stroke, crank, pod size, servo positions |

| Figure | Value | Origin | Used on |
| :--- | :--- | :--- | :--- |
| Old mining sites never rehabilitated | about 70 | phase1-report | 2 |
| Uranium in the ore | 57–62 ppm | phase1-report | 2 |
| Writer: exploration complete | 6.3 min | replay | 4 |
| Writer: back at the exit | 7.2 min | replay | 4 |
| Writer: distance | 185 m | replay | 4 |
| Beacons dropped | 75 | replay | 4, 10 |
| Trail beacons | 55 | replay | 4 |
| Keep-out radius around a danger | 1.2 m | explorer | 4 |
| Record size | 44 bytes | lmb2 | 5 |
| Header / signed record / MAC | 6 / 30 / 8 bytes | lmb2 | 5 |
| Time on air at SF9 | 288 ms | lmb2 | 5 |
| Coordinate resolution | 1.1 cm | lmb2 | 5 |
| Records cached per beacon | 48 | lmb2 | 6 |
| Survivors holding a crushed beacon's record | 13–29 | lmb2 | 6 |
| Time to "LOST?" at the Command Post | 7–10 min | lmb2 | 6 |
| False loss alarms | none in 40+ runs | lmb2 | 6 |
| Gas half-life | 10 min | lmb2 | 7 |
| Victim half-life | 1 h | lmb2 | 7 |
| Structural half-life | 24 h | lmb2 | 7 |
| Obstruction half-life | 48 h | lmb2 | 7 |
| Forget threshold | 0.05 | lmb2 | 7 |
| Quorum | 2 of 3 gateways | ona | 8 |
| Unconfirmed after | 4 s | ona | 8 |
| Quarantine after | 3 bad frames | ona | 8 |
| MISSION frame targets per frame | up to 9 | ona | 9 |
| Briefing repeat | every 8 s, up to 12 times | ona | 9 |
| Iridium SBD message | 340 bytes | ona | 9 |
| Executor: first treatment (miner) | 1.3 min | replay | 10 |
| Executor: mission complete | 3.9 min | replay | 10 |
| Executor: targets treated | 5 of 5 | replay | 10 |
| Executor: distance | 115 m | replay | 10 |
| Standoff: victim / danger | 0.8 m / 1.6 m | executor | 10 |
| LiDAR scan rate | 12 Hz | bench | 11 |
| Motor PWM ceiling | about 61 % | bench | 11 |
| Watchdog | 0.5 s | bench | 11 |
| Ultrasonic stop | 120 mm | bench | 11 |
| Motor battery | 3S LiPo, 5000 mAh | bench | 11 |
| Dropper stroke | 40 mm | dropper | 12 |
| Crank radius | 20 mm | dropper | 12 |
| Pod size | 36 × 50 × 18 mm | dropper | 12 |
| Automated checks passing | 293 (sum of the nine suites below) | phase1-report | 13 |
| Writer runs | 21 / 21 | phase1-report | 13 |
| Missions | 27 / 27 | phase1-report | 13 |
| ROS 2 node checks | 71 / 71 | phase1-report | 13 |
| Beacon graph | 21 / 21 | phase1-report | 13 |
| Robots → ONA → briefing | 18 / 18 | phase1-report | 13 |
| ONA unit tests | 70 / 70 | ona | 13 |
| ONA whole-zone missions | 20 / 20 | ona | 13 |
| Codec cross-check | 3 / 3 | ona | 13 |
| LMB2 stress matrix | 42 / 42 | lmb2 | 13 |
| Radon workplace level | 1000 Bq/m³ | gafsa-mine | 2 |
| Gas alarms | CO 100 ppm, NO₂ 5, H₂S 10, CH₄ 20 %LEL, O₂ below 19.5 % | gafsa-mine | 2 |
| ESP32 serial link | 115200 baud | bench | 11 |
| MISSION frame type | 0x24 | ona | 9 |
| Ranging error with wall correction | 0.42 m RMS | ona | 14 |
| Rock attenuation in the mine model | about 8 dB per metre | gafsa-mine | 14 |
| Hardware estimate | TND 3380 | phase1-report | 14 |

## Outline

| # | Archetype | Title — a claim, not a topic | Bottom line |
| :-- | :--- | :--- | :--- |
| 1 | A-11 Manifesto Line | The mine keeps its own map | Two robots and a chain of radio beacons give rescuers a map of the mine before anyone enters. |
| 2 | A-03 Single Number | Rescuers enter old mines blind | About 70 old Gafsa mining sites were never rehabilitated, and underground no GPS or phone signal reaches them. |
| 3 | A-10 Architecture View | Two robots share one memory | Every record travels beacon, gateway, ONA, Command Post, and no robot ever talks to the surface directly. |
| 4 | A-05 Animated Trajectory | The Writer maps and marks | In the Gafsa simulation the Writer mapped the whole panel, dropped 75 beacons and was home in 7.2 min. |
| 5 | A-10 Architecture View | 44 bytes, signed at the source | One record fits in one 288 ms LoRa frame and cannot be changed without the mission key. |
| 6 | A-07 Before / After | A crushed beacon is not forgotten | Neighbours keep a crushed beacon's record and flag it lost after 7–10 min, with no false alarm in 40+ runs. |
| 7 | A-06 Small Multiple | Old dangers fade at their pace | A gas reading loses half its confidence every 10 min, while a roof warning keeps it for 24 h. |
| 8 | A-10 Architecture View | Two of three gateways must agree | A record reaches the map only when two gateways heard exactly the same signed bytes. |
| 9 | A-08 Process / Flow | The surface sends signed missions | The operator picks targets, the ONA signs one MISSION frame, and it repeats until the Executor acknowledges. |
| 10 | A-05 Animated Trajectory | The Executor needs only the beacons | Using only the beacon frames, the Executor treated all 5 targets in 3.9 min, the miner first. |
| 11 | A-10 Architecture View | The Writer is a real robot | ROS 2 Lyrical runs on a Raspberry Pi 4, with an ESP32 on the wheels and a 12 Hz LiDAR. |
| 12 | A-10 Architecture View | One servo drops each beacon | A half turn of the crank pushes one pod 40 mm, and both ends of the stroke hold without torque. |
| 13 | A-03 Single Number | 293 automated checks pass | All 293 automated checks pass, from 21 Writer runs to the 42-scenario radio stress matrix. |
| 14 | A-12 Uncomfortable Truth | Real rock is still untested | Before a real mine, the radio must be measured through real rock and the robot must be ATEX-rated. |
| 15 | A-14 Verdict / Close | Test the chain in real rock | Next step: measure beacon range through real rock in a Gafsa gallery. |
