# The Living Map — slide-by-slide specification

Expanded from the outline in `living-map.foundation.md`, page by page. Nine fields per slide, and an optional tenth.

Stages (the ruler): 0 The gap (slides 1–3) · 1 Writer (4) · 2 Memory (5–7) · 3 Surface (8–9) · 4 Executor (10) · 5 Prototype (11–12) · 6 Proof (13–15).

Two changes from the outline, both to titles only, so the bottom lines are untouched: slide 9's title was 7 words and is now "The surface sends signed missions"; slide 14's title promised ranging while its bottom line is about rock and certification, so it is now "Real rock is still untested".

## Slide 1 — The mine keeps its own map

- **Archetype.** A-11 Manifesto Line.
- **Title.** The mine keeps its own map
- **Bottom line.** Two robots and a chain of radio beacons give rescuers a map of the mine before anyone enters.
- **Structure.** Eyebrow, the headline set large, a standfirst naming the team and occasion, the bottom line. No body content beyond a thin strip drawing of the beacon chain under the headline.
- **Text.** Eyebrow: "TSYP14 · IEEE RAS × AESS". Standfirst: "Team WAHCHEY · The Living Map: spatial memory for emergency robots · Gafsa phosphate basin".
- **Visuals.** A single line of beacons running from a portal mark into rock, joined by labelled radio hops ("LoRa 868 MHz"). Encodes the idea: the map is a chain inside the mine.
- **Animations.** Rise on entry only.
- **Interactive elements.** None.
- **Sources.** none
- **Notes.** Say the team name and the challenge name, then the bottom line. Nothing else.

## Slide 2 — Rescuers enter old mines blind

- **Archetype.** A-03 Single Number.
- **Title.** Rescuers enter old mines blind
- **Bottom line.** About 70 old Gafsa mining sites were never rehabilitated, and underground no GPS or phone signal reaches them.
- **Structure.** Left: the figure "70" at display size with its unit line. Right: three fragments. Tier two: the five dangers and their alarm levels.
- **Text.** Unit: "old mining sites never rehabilitated". Fragments: "GPS and phones stop at the portal" · "Radon from ore holding 57–62 ppm uranium" · "Bad air, loose roofs, fires, trapped miners". Disclosure label: "What a rescuer meets underground".
- **Visuals.** None beyond the figure.
- **Animations.** Count-up on the figure, once.
- **Interactive elements.** Disclosure, kind `scope`: rows Roof (sag in mm, never driven under) · Radon (1000 Bq/m³ workplace level) · Bad air (CO 100 ppm, NO₂ 5, H₂S 10, CH₄ 20 %LEL, O₂ below 19.5 %) · Fire (diesel loaders, belts, cables) · Victim (reached first).
- **Sources.** phase1-report; gafsa-mine
- **Notes.** The site in the deck is a simulated room-and-pillar panel anchored at the Métlaoui mine, not a CPG plan. Say so if asked.

## Slide 3 — Two robots share one memory

- **Archetype.** A-10 Architecture View.
- **Title.** Two robots share one memory
- **Bottom line.** Every record travels beacon, gateway, ONA, Command Post, and no robot ever talks to the surface directly.
- **Structure.** One SVG across the body: the underground side on the left (Writer, beacon chain, Executor), the portal as a vertical rule, the surface on the right (three gateways, ONA, Command Post). Connectors labelled. No tier two.
- **Text.** Node labels: Writer · Beacons · Executor · gw1, gw2, gw3 · ONA · Command Post. Edge labels: "drops beacons" (Writer → Beacons) · "LoRa 868 MHz, 44-byte records" (Beacons → gateways) · "USB" (gateways → ONA) · "LTE, Iridium backup" (ONA → Command Post) · "signed MISSION frame" (Command Post → ONA → gateways → Executor, dashed back path) · "follows next hops" (Executor ← Beacons). Region labels: "Underground: no GPS, no network" · "Surface".
- **Visuals.** The architecture diagram. Encodes the single path every record takes and the one place inside meets outside.
- **Animations.** Current (dashed, slow) on the record path, encoding the direction records travel.
- **Interactive elements.** None.
- **Sources.** ona; lmb2

## Slide 4 — The Writer maps and marks

- **Archetype.** A-05 Animated Trajectory.
- **Title.** The Writer maps and marks
- **Bottom line.** In the Gafsa simulation the Writer mapped the whole panel, dropped 75 beacons and was home in 7.2 min.
- **Structure.** Left two thirds: the mine panel in plan view (rock, galleries), the Writer's path drawing itself, beacons appearing at their drop points, keep-out circles appearing where dangers were seen, a mission clock. Right third: three fragments. Tier two: how the run was produced.
- **Text.** Clock: "T+ mm:ss". Fragments: "Explored in 6.3 min, home at 7.2" · "185 m driven, no collision" · "75 beacons, 55 of them trail". Map labels: "Portal", "Radon", "Fire", "Roof", "Bad air", "Miner". Disclosure label: "How this run was recorded".
- **Visuals.** The plan view from the replay data. Encodes where the robot went over time and where it left beacons.
- **Animations.** Licensed long motion, `illustration`: the recorded run plays once in about 12 s (time compressed about 36×). Encodes elapsed mission time.
- **Interactive elements.** Disclosure, kind `derivation`: rows Code (the robot's own explorer_core, beacon_logic and mission_log modules) · Simulator (the 2D simulator, Gafsa world, seed 1) · Planner (Dijkstra on the inflated SLAM map, pure pursuit) · Dangers (each a 1.2 m keep-out zone; the Writer turns back along its trail).
- **Sources.** replay; explorer
- **Notes.** If the live robot is ready, say the real Writer runs the same explorer code; demo comes after slide 11.

## Slide 5 — 44 bytes, signed at the source

- **Archetype.** A-10 Architecture View.
- **Title.** 44 bytes, signed at the source
- **Bottom line.** One record fits in one 288 ms LoRa frame and cannot be changed without the mission key.
- **Structure.** Body: a byte map, 44 cells in two rows of 22, grouped into header (6, unsigned), record (30, signed) and MAC (8), with the real bytes of beacon #53 (the miner) in each cell and field names under the groups. Below: three fragments. Tier two: what each field holds.
- **Text.** Group labels: "Header · 6 B · rewritten at each hop" · "Record · 30 B · signed" · "MAC · 8 B". Fragments: "288 ms on air at SF9" · "Position to 1.1 cm" · "HMAC-SHA256 cut to 64 bits". Disclosure label: "What the 30 signed bytes hold".
- **Visuals.** The byte map. Encodes the split between what may change in transit and what is sealed.
- **Animations.** Rise only.
- **Interactive elements.** Disclosure, kind `scope`: rows Identity (origin id, version) · Kind (victim, gas, radiation, fire, roof, obstruction, exit, trail and the mine kinds) · Position (latitude and longitude × 10⁷, error in 0.1 m) · Danger (severity, confidence) · Way out (next beacon id, distance, bearing) · Time (timestamp, TTL, half-life).
- **Sources.** lmb2

## Slide 6 — A crushed beacon is not forgotten

- **Archetype.** A-07 Before / After.
- **Title.** A crushed beacon is not forgotten
- **Bottom line.** Neighbours keep a crushed beacon's record and flag it lost after 7–10 min, with no false alarm in 40+ runs.
- **Structure.** The same network drawing twice, side by side: seven beacons in a corridor and a gateway. In "After", one beacon is crossed out; its record is drawn as copies held by its neighbours, and the gateway shows "LOST?". The one change is marked. Three fragments under the pair.
- **Text.** Panel labels: "Before" · "After: one beacon crushed". The drawing is a schematic of seven beacons, labelled as such. Fragments: "Each beacon caches 48 records" · "13–29 survivors held the record" · "Route to the exit still runs through it".
- **Visuals.** Before/after network. Encodes that losing a node removes a radio, not the information.
- **Animations.** Rise only.
- **Interactive elements.** None.
- **Sources.** lmb2

## Slide 7 — Old dangers fade at their pace

- **Archetype.** A-06 Small Multiple.
- **Title.** Old dangers fade at their pace
- **Bottom line.** A gas reading loses half its confidence every 10 min, while a roof warning keeps it for 24 h.
- **Structure.** Four small charts on identical axes (0–2 h, confidence 0–1): Gas, Victim, Roof, Rubble. A dashed line at 0.05 marks "forgotten". Under them the formula as one line.
- **Text.** Panel titles: "Gas · half-life 10 min" · "Victim · 1 h" · "Roof · 24 h" · "Rubble · 48 h". Formula: "confidence now = confidence at drop × 2^(−age / half-life)". Note: "below 0.05 a record is forgotten".
- **Visuals.** Small multiple of decay curves. Encodes, by position on shared axes, how long each kind stays trusted.
- **Animations.** Rise on the four panels, staggered.
- **Interactive elements.** None.
- **Sources.** lmb2

## Slide 8 — Two of three gateways must agree

- **Archetype.** A-10 Architecture View.
- **Title.** Two of three gateways must agree
- **Bottom line.** A record reaches the map only when two gateways heard exactly the same signed bytes.
- **Structure.** Three gateways on the left each passing a frame to the ONA; inside the ONA two steps, "check the signature" then a decision "2 of 3 identical?", branching to "confirmed" and "unconfirmed after 4 s". Fragments to the right. Tier two: what the vote stops.
- **Text.** Frames, labelled "example": gw1 and gw2 carry the last four MAC bytes of beacon #53's real frame ✓; gw3 carries a forged copy whose MAC differs ✗. Steps: "check HMAC with the ONA's own key" · decision "2 of 3 identical?" · branches "yes: on the map" / "no: dashed pin, 1/3, after 4 s". Fragments: "gw1 at the portal" · "gw2 and gw3 on the cable backbone" · "3 bad frames: gateway quarantined". Disclosure label: "What a signature alone cannot stop".
- **Visuals.** Vote diagram with one decision node. Encodes the order of the two checks.
- **Animations.** Rise only.
- **Interactive elements.** Disclosure, kind `condition`: rows Hacked gateway (it holds the key, so it can sign a fake record; one gateway alone never reaches a quorum) · Stolen key near one gateway (only that gateway hears it) · Two versions (the majority wins and the outvoted gateway is named).
- **Sources.** ona

## Slide 9 — The surface sends signed missions

- **Archetype.** A-08 Process / Flow.
- **Title.** The surface sends signed missions
- **Bottom line.** The operator picks targets, the ONA signs one MISSION frame, and it repeats until the Executor acknowledges.
- **Structure.** Four steps left to right with labelled connectors and one branch: Operator → ONA → three gateways → Executor; from the Executor a decision "ACK heard?" — yes ends the repeats, no loops back "repeat every 8 s, up to 12 times". Fragments under the flow.
- **Text.** Steps: "Operator picks targets on the map" · "ONA signs a MISSION frame" · "All three gateways transmit" · "Executor checks the signature". Connector labels: "dispatch" · "type 0x24, up to 9 targets" · "LoRa" · "ACK inside its next ping". Fragments: "Map positions turned into GPS at the ONA" · "LTE first, Iridium 340-byte backup" · "Call back sends a signed abort".
- **Visuals.** The dispatch flow with its one branch. Encodes the retry loop.
- **Animations.** Current on the forward path.
- **Interactive elements.** None.
- **Sources.** ona

## Slide 10 — The Executor needs only the beacons

- **Archetype.** A-05 Animated Trajectory.
- **Title.** The Executor needs only the beacons
- **Bottom line.** Using only the beacon frames, the Executor treated all 5 targets in 3.9 min, the miner first.
- **Structure.** The same plan view as slide 4, no SLAM map: the beacon tree, the five targets numbered in order, the Executor's path drawing, each target turning to "treated". Fragments to the right. Tier two: the route rule and standoffs.
- **Text.** Target labels: "1 Miner" · "2 Bad air" · "3 Fire" · "4 Roof" · "5 Radon". Fragments: "Miner reached at 1.3 min" · "5 of 5 treated, 115 m" · "No map from the Writer". Disclosure label: "How it finds its way".
- **Visuals.** Plan view with tree and route. Encodes the order of treatment and that the path follows the beacon chain.
- **Animations.** Licensed long motion, `illustration`: the recorded run plays once in about 10 s. Encodes elapsed mission time.
- **Interactive elements.** Disclosure, kind `derivation`: rows Input (75 records, each signature verified) · Route (up the next hops to the common beacon, then down) · Standoff (0.8 m for a victim, 1.6 m for a danger) · Order (victims first, then the nearest target along the tree).
- **Sources.** replay; executor

## Slide 11 — The Writer is a real robot

- **Archetype.** A-10 Architecture View.
- **Title.** The Writer is a real robot
- **Bottom line.** ROS 2 Lyrical runs on a Raspberry Pi 4, with an ESP32 on the wheels and a 12 Hz LiDAR.
- **Structure.** A top-view drawing of the robot with labelled parts, and the three USB links from the Pi drawn and labelled. Right: three fragments (the safety stops). Tier two: what runs where.
- **Text.** Part labels: YDLIDAR X2 · Raspberry Pi 4 · ESP32 · 2 × L298N · 4 TT motors, no encoders · USB webcam · HC-SR04 · 3S LiPo 5000 mAh · beacon dropper. Link labels: "USB serial, 115200" (Pi–ESP32) · "USB" (Pi–LiDAR, Pi–webcam). Fragments: "0.5 s watchdog stops the motors" · "Ultrasonic stop under 120 mm" · "Nothing wired to the Pi's pins". Disclosure label: "What runs where".
- **Visuals.** Annotated top view. Encodes what the robot is made of and how its parts are linked.
- **Animations.** Rise only.
- **Interactive elements.** Disclosure, kind `scope`: rows ESP32 (motor PWM, capped near 61 % for 6 V motors; stops) · Pi 4 (LiDAR driver, camera, base bridge) · Laptop (slam_toolbox, explorer, beacon drop node, RViz) · Link (ROS 2 over Wi-Fi).
- **Sources.** bench
- **Notes.** Live demo here: power on, `~/start_robot.sh`, then the laptop launch; show the LiDAR scan and the map in RViz.

## Slide 12 — One servo drops each beacon

- **Archetype.** A-10 Architecture View.
- **Title.** One servo drops each beacon
- **Bottom line.** A half turn of the crank pushes one pod 40 mm, and both ends of the stroke hold without torque.
- **Structure.** A section drawing of the dropper: three pods stacked in the shaft, the pusher under the stack, the yoke slot, the crank and servo; the stroke dimensioned; the two dead centres marked "S 0 rest" and "S 180 drop". Fragments under it.
- **Text.** Labels: "pods 36 × 50 × 18 mm" · "pusher" · "slotted yoke" · "crank r 20 mm" · "SG90 servo" · "exit to the robot's right". Dimension: "stroke 40 mm". Fragments: "3 pods per load" · "PLA, printed without supports" · "Servo on GPIO 5, own 5 V supply".
- **Visuals.** The mechanism. Encodes why the servo needs no holding torque: the crank sits on the stroke's axis at both ends.
- **Animations.** Rise only.
- **Interactive elements.** None.
- **Sources.** dropper; bench

## Slide 13 — 293 automated checks pass

- **Archetype.** A-03 Single Number.
- **Title.** 293 automated checks pass
- **Bottom line.** All 293 automated checks pass, from 21 Writer runs to the 42-scenario radio stress matrix.
- **Structure.** The figure "293" with its unit; right: three fragments. Tier two: the nine suites and their counts.
- **Text.** Unit: "checks, none failing". Fragments: "C firmware, Python and ONA make identical bytes" · "Lying gateway, forged victim, crushed beacon all tested" · "Both replays come from the robots' own code". Disclosure label: "The nine suites".
- **Visuals.** None beyond the figure.
- **Animations.** Count-up on the figure, once.
- **Interactive elements.** Disclosure, kind `derivation`: rows Writer runs 21 · Missions 27 · ROS 2 nodes 71 · Beacon graph 21 · Robots → ONA 18 · ONA units 70 · Zone missions 20 · Codec cross-check 3 · Stress matrix 42 · Total 293.
- **Sources.** phase1-report; ona; lmb2

## Slide 14 — Real rock is still untested

- **Archetype.** A-12 Uncomfortable Truth.
- **Title.** Real rock is still untested
- **Bottom line.** Before a real mine, the radio must be measured through real rock and the robot must be ATEX-rated.
- **Structure.** Three fragments, each a named gap. Tier two: what a deployment needs.
- **Text.** Fragments: "Rock at 8 dB per metre is a model" · "Ranging to 0.42 m is a simulation figure" · "Our chassis is a lab robot". Disclosure label: "What a real mine requires".
- **Visuals.** None.
- **Animations.** Rise only.
- **Interactive elements.** Disclosure, kind `condition`: rows Certification (ATEX Group I M2, IECEx Mb) · Body (IP67, tracks, sealed LiFePO₄) · Beacons (intrinsically safe, at every junction) · Survey (beacon spacing from measured range) · Cost today (hardware estimate TND 3380).
- **Sources.** gafsa-mine; ona; phase1-report

## Slide 15 — Test the chain in real rock

- **Archetype.** A-14 Verdict / Close.
- **Title.** Test the chain in real rock
- **Bottom line.** Next step: measure beacon range through real rock in a Gafsa gallery.
- **Structure.** Headline, the bottom line set as the closing line, one supporting line.
- **Text.** Supporting line: "Then the beacon spacing comes from measurement, not from a model."
- **Visuals.** None.
- **Animations.** Rise only.
- **Interactive elements.** None.
- **Sources.** none

## Specification review (stage 5)

| ID | Severity | Slide | Finding | Fix |
| :-- | :--- | :--- | :--- | :--- |
| R1 | Major | 13 | "Every number in this deck re-runs" is false for the bench figures (12 Hz is a measurement). | Replaced with "Both replays come from the robots' own code". |
| R2 | Major | 6 | "Beacon #4" reads as real data on a schematic. | Unnumbered, and the drawing labelled a schematic. |
| R3 | Minor | 8 | Gateway frames were invented bytes. | gw1/gw2 use #53's real MAC bytes; gw3 is labelled a forged copy; the frames are labelled "example". |
| R4 | Minor | 9, 14 | Titles: one over six words, one promising a different point than its bottom line. | Retitled; bottom lines unchanged (recorded at the top). |
| R5 | Note | all | Spine holds: each slide hands the record to the next component, prototype and proof come after the mechanism, the close asks for the step that retires the largest risk (slide 14). | — |

Counts: Major 2 · Minor 2 · Note 1, all fixed. Nothing left open.

## Open — needs a decision

| # | The question | Why it matters | Proposed |
| :-- | :--- | :--- | :--- |
