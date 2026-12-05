LIVING MAP - WRITER AND EXECUTOR ROBOT CHASSIS (3D-printable)        v2, 13 Nov 2026
===================================================================================
Designed for: JGA25-370 12 V encoder gearmotors, 3S LiPo (up to 106 x 36 x 28 mm),
Raspberry Pi 3/4/5 (same 58 x 49 mm holes), Raspberry Pi Pico, MG90S / SG90 servo,
Raspberry Pi Camera (21 x 12.5 mm holes), 220 x 220 mm print bed.
Every STL is already in its print orientation. NO SUPPORTS for any part.

WHAT CHANGED SINCE v1 (12 Nov) AND WHY
  1. Beacon provisioning contacts (critical). The software provisions each real
     beacon over a serial port BEFORE it is released (beacon_record_node.py,
     serial:=/dev/ttyUSB0: KEY / TIME / PROV / SEED). v1 had no electrical path to
     a beacon inside the magazine, so every beacon would have been dropped blank.
     v2: 3 spring pogo pins in the magazine floor touch 3 flush screw-head pads
     under the lowest beacon (UART: RX, GND, TX). The stack's weight presses the
     pads on the pins. The pusher has a notch so it passes over the pins.
  2. Keyed beacon. A 4 mm chamfer on one vertical edge of the beacon and a rib in
     the matching corner of the magazine: a beacon can only be loaded the right way
     round (pads on the pins, never TX/RX swapped). Checked in CAD: rotated 180 deg
     or upside down, the beacon hits the rib.
  3. Beacon case interior. v1 had screw bosses in the middle of both ends (only
     54 mm free length). v2 uses corner blocks: a 64 x 28 mm full-length bay
     (y +-14) and a 52 x 40 mm full-width bay (x +-26), 19 mm deep.
  4. Antenna holes. Two 6.6 mm holes in the top deck for SMA bulkheads of the
     robot's own radios (LoRa 868 MHz: ROBOT frames to the gateways, the Executor's
     LoRa receiver; second hole: ranging radio or spare). The antennas hang DOWN
     between the decks so they never cross the LiDAR scan plane.
  5. Caster shims (0.6 and 1.0 mm). The marble sits 1.2 mm above the floor with
     bare 65 mm wheels, more with tyres. Shims set the gap on the real robot.
  6. build.py: magazine capacity N_BEACON is a parameter (tower and Writer posts
     follow), output folder relative to the script, pins and real beacon shapes in
     the interference check.

PRINT THIS FIRST (20 min):  stl/00_fit_test.stl
  Motor face (8 mm hole + 2 countersunk M3 at 17 mm), servo cut-out with its 2
  screw holes, one screw pillar. Check: motor screws in, servo drops in, an M3
  screw bites in the pillar.

PARTS TO PRINT
  Both robots (one set per robot)
    01_base_deck          x1   lower deck: motor walls, battery bay, pillars
    02_mid_deck           x1   Pi, Pico, servo cut-out, switch hole, pogo-pin holes
    03_top_deck           x1   LiDAR deck (slots fit any square hole pattern), 2 antenna holes
    05_caster_cup         x2   holds a 16 mm glass marble (front and rear)
    05b_caster_shim_0.6   x2   + 05b_caster_shim_1.0 x4 (stack as needed, see CASTERS)
    06_front_panel        x1   camera holes; 40 mm fan window (Executor tool)
    07_wheel              x2   65 mm, 4 mm D-shaft, 2 O-ring grooves
  Writer only
    04_post_writer_120    x4   LiDAR deck posts
    10_writer_magazine_tower x1  holds 5 beacons, key rib, pogo-pin holes
    11_writer_pusher      x1
    12_writer_crank       x1
    13_writer_chute       x1
    20_beacon_case + 21_beacon_lid   x1 per beacon (68 x 44 x 23 mm outside)
  Executor only
    04_post_executor_80   x4

PRINT SETTINGS
  PLA or PETG, 0.2 mm layers, 0.4 mm nozzle, 4 walls, 25-30 % infill.
  Pusher, crank, wheels, caster cups: 50 % infill. Shims: 100 %.
  Tower: add a 5 mm brim (tall part).
  Pin holes are 2.1 mm: check a pin pushes in firmly; ream with a 2.0 mm drill
  if it is too tight.

HARDWARE (per robot)
  M3 x 6 countersunk   4    motors to the walls (must be countersunk: the wheel
                            runs 1.2 mm from the wall)
  M3 x 10 pan head     16   8 deck pillars + 8 post ends  (Writer: +4 = 20)
  M3 x 8 / M3 x 10 pan 4    casters: x 8 with bare wheels, x 10 with O-rings (shims)
  M3 x 6 or x 8 pan    2    front panel                   (Writer: +8 = 10)
  M3 x 8 + M3 nut      2    wheel set screws (printed wheels)
  O-ring 60 x 3 mm NBR 4    tyres, 2 per wheel, in the grooves (PLA alone slips
                            and ruins the odometry)
  M2.5 x 6             4    Raspberry Pi          M2 x 6   4   Pico
  16 mm glass marble   2    casters
  zip ties 2.5 mm      4    motor bodies; velcro strap 20 mm for the battery
  SMA bulkhead jack    1-2  antennas (6.6 mm hole); short 868 MHz antenna:
                            Writer <= 110 mm long, Executor <= 70 mm (stubby/helical)
  Writer:
    servo's own 2 screws
    pogo pin, 2.0 mm barrel, about 10 mm long, stroke >= 1.5 mm, solder tail   x3
    3.3 V USB-UART adapter (CP2102 or CH340, 3.3 V logic)                      x1
  Per beacon:
    M3 x 8 countersunk 2 (lid)
    M2 x 6 countersunk + M2 nut 3 (contact pads, heads flush underneath)
  M3 screws thread straight into the plastic (2.9 mm holes). Do not overtighten.

MOTORS
  JGA25-370, 12 V, with Hall encoder. 170 rpm (0.58 m/s with 65 mm wheels,
  recommended indoors) or 280 rpm (0.95 m/s). Before printing the wheels, measure
  the shaft: it must stick out at least 9.5 mm from the gearbox face, or the set
  screw (7.7 mm from the face) misses the flat.

BEACON ELECTRONICS: WHAT FITS
  Inside: 64 x 28 mm along the whole length or 52 x 40 mm across, 19 mm deep
  (the lid ring takes the top 2 mm at the walls). Pad nuts take a 7 mm strip
  along the front wall (y 13 to 20 mm) between x -11 and +11.
  - ESP32 + SX1276 board (the firmware: "ESP32 Dev Module or TTGO LoRa32"),
    max 62 x 27 mm, or two smaller boards side by side.
  - 1S LiPo (3.7 V) max 35 x 25 x 5 mm under the board (e.g. 402535, 502535).
    A CR2032 coin cell CANNOT run an ESP32 + LoRa transmitter (peaks of
    100-250 mA): it browns out. Use a LiPo.
  - Antenna: an 868 MHz flexible (FPC) antenna with U.FL, stuck to the inside of
    the lid, or a short helical spring antenna. Do NOT coil a quarter-wave wire
    flat around the lid: that detunes it badly.
  - Switch on (plug the battery) before loading the beacon in the magazine.

CONTACT PADS AND WIRING (view from ABOVE, robot front up; key chamfer front-right)
  pad / pin at x = -8 mm (left)    beacon RX0 (GPIO3)  <-  adapter TXD
  pad / pin at x =  0 mm (centre)  GND                 --  adapter GND
  pad / pin at x = +8 mm (right)   beacon TX0 (GPIO1)  ->  adapter RXD
  Inside the beacon: M2 screw from below, ring terminal + nut inside, wire to the
  board's TX0 / RX0 / GND header pins. 3.3 V logic only, never 5 V.
  The adapter plugs into the Pi: beacon_record_node serial:=/dev/ttyUSB0.
  If your beacon board has its own USB chip on GPIO1/3, test provisioning through
  the pads with the board's USB cable unplugged before the competition.

ASSEMBLY ORDER
  1. Base: marbles into the cups, cups under the deck (2 screws each; shims
     between cup and deck, see CASTERS).
  2. O-rings on the wheels. Motors from inside, 2 countersunk screws each from
     outside, zip tie the body through the two slots. Wheels on, set screw on the
     shaft flat.
  3. Motor driver, 5 V converter and (Writer) USB-UART adapter on the hole grid
     behind the motors. Keep parts under the servo (x -6 to 17, y -41 to -29)
     below 11 mm.
  4. Writer: servo into the mid deck FROM BELOW (shaft up, shaft at the tower
     end of the cut-out), its 2 screws from below.
  5. Writer: tower on the mid deck (6 screws) so the 3 pin holes line up. Push
     the 3 pogo pins in from above until the tips stand 1.5 mm above the tower
     floor; a drop of glue below. Solder the 3 wires under the mid deck.
  6. Mid deck on the 8 pillars. Pi at the front, Pico at the left rear.
  7. Writer: glue the servo's straight horn into the channel under the crank
     (CA glue or epoxy; horn flush with the crank underside; you can also
     drive the 2 small servo screws through the 1.6 mm holes into the horn).
     Set the servo to 0 deg, put the crank on pointing FORWARD, horn screw through
     the 5 mm hole. Drop the pusher in from the front so the crank pin enters the
     groove under it. Chute under the rear edge of the mid deck (2 screws).
  8. Front panel (2 screws), 4 posts, top deck, LiDAR, SMA bulkheads. Writer: 4
     more screws through the top deck into the tower columns.
  9. Battery slides in from the front under the mid deck; strap through the
     two slots.

CASTERS
  On a flat table, robot fully loaded (battery, 5 beacons): each marble should
  clear the table by 0.2 to 0.4 mm (a sheet of paper slides under it with light
  drag). Bare wheels: about 1.0 mm of shims. With the O-rings the axle rises
  about 1.7 mm: about 2.6 mm of shims (1.0 + 1.0 + 0.6). Too little gap and a
  drive wheel can lift on a bump; too much and the robot rocks, which tilts the
  camera and spoils the camera range estimate.

DISPENSER (Writer)
  Servo 0 deg = pusher back (rest). 180 deg = lowest beacon pushed out the back.
  Calibrate the pulse widths (about 500 to 2500 us) so the servo really reaches
  0 and 180 deg: the full 50 mm stroke needs it.
  One drop = PROV/SEED through the pads (beacon still in the magazine, answer OK)
  -> 0 -> 180 (0.6 s) -> wait 0.3 s -> 0. The next beacon falls onto the pins by
  itself. Load beacons through the opening in the top deck, key chamfer at the
  front-right. After each drop drive forward at least 5 cm before turning.

NUMBERS FOR THE SOFTWARE (URDF / parameters of the REAL robots)
  The Gazebo model is a bigger 0.43 x 0.38 m skid-steer robot. For the real robots:
  wheel radius            0.0325 m bare, about 0.034 m with O-rings (MEASURE:
                          drive 2 m straight and compare)
  wheel separation        0.206 m (centre to centre of the printed wheels)
  LiDAR                   5 mm ahead of the axle centre; deck top 0.178 m
                          (Writer), 0.138 m (Executor) above the ground + the
                          LiDAR's own optical height
  camera                  about 0.09 m ahead of the axle, lens centre about 0.116 m
                          above the ground (centre of the 4 camera holes)
  robot radius            0.119 m (wheels); Writer: the chute reaches 0.141 m
                          behind the axle, so use 0.15 m as the turning radius
  beacon drop point       about 0.16 m behind the axle: measure 5 drops and set
                          magazine_x
  magazine_capacity       5 (not 120). Keep at least 2 in reserve for hazards.
  ground clearance        15.7 mm under the deck, 5.7 mm under the caster cups.
                          A beacon (23 mm) is taller than that and lies below the
                          LiDAR plane: the robots cannot drive over beacons, so
                          every dropped beacon must be an obstacle in the planners.

WHAT WAS CHECKED, AND WHAT WAS NOT
  Checked in CAD (build.py): no part overlaps another, the motors, battery,
  servo, Pi, Pico, pogo pins or the beacons, with the pusher back, half way and
  fully out. A beacon loaded the wrong way hits the key rib. All STL files are
  closed solids.
  NOT checked on a real print. Things that depend on your exact parts:
   - JGA25 motor length: up to 75 mm with the encoder fits back to back.
     Shaft length: see MOTORS.
   - Servo horn: the channel is 8.6 mm wide, 20 mm long, 5.2 mm deep.
   - LiDAR: slots take M2.5/M3 screws on any square pattern from 26 to 73 mm
     (holes 36 to 104 mm apart diagonally).
   - Pogo pins: 2.1 mm holes for a 2.0 mm barrel.
  step/ holds every part plus WRITER_assembly.step and EXECUTOR_assembly.step
  for Fusion 360 / FreeCAD / SolidWorks. build.py regenerates everything
  (pip install cadquery; python build.py; output in ./out).
