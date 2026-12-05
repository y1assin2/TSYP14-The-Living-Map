BEACON DROPPER FOR THE ENSIT ROBOT  (3 beacons, PLA, bolt-on at the back)     24 Nov 2026
=====================================================================================
Full instructions: guide v3, "Part 10: beacon dropper".

HOW IT WORKS
  3 beacon pods stand in a shaft. A pusher under the shaft, moved by an upside-down
  SG90/MG90S servo through a crank, pushes the lowest pod sideways out of the shaft
  (towards the robot's RIGHT). It falls about 3 cm to the floor. While pushing, the top
  of the pusher holds the other pods up; when it comes back, the next pod drops into
  place by itself.
  Servo 0 deg = rest, 180 deg = drop. Both ends are dead centres: the servo carries no
  load at rest and the exact angle does not matter (10 deg off = 0.3 mm).

PRINT (PLA, 0.2 mm layers, 0.4 mm nozzle, 4 walls, NO supports, every STL is already
in its print orientation)
  D0_fit_test          x1  PRINT FIRST (20 min): servo hole, M3 nut slot, horn recess
  D1_body              x1  30 % infill, 5 mm brim           ~2 h 30
  D2_pusher            x1  50 % infill                      ~1 h
  D3_crank             x1  100 % infill                     ~15 min
  D4_servo_bridge      x1  30 %                             ~20 min
  D5_bracket           x1  40 %                             ~1 h
  B1_beacon_case_x3    x3  30 %
  B2_beacon_lid_x3     x3  30 %

BUY / FIND
  1 servo SG90 or MG90S (metal gears better) with its single-arm horn, 2 tab screws and
    the horn screw
  1 small 5 V buck converter (Mini-360, MP1584 or LM2596), 1 capacitor 470 uF 10 V or more
  M3 x 10 pan head  x4 (bridge)   M3 x 10 + M3 nut  x3 (body to bracket)
  M3 x 12 + nut + washer x2-3 (bracket to the deck)  or VHB foam tape + 2 zip ties
  per beacon: 2 x M3 x 8 countersunk (lid)
  CA glue (super glue) or 5-minute epoxy (horn into the crank)
  optional: a few M3 washers (servo height), candle wax (pusher)

SIZES
  module 101 x 67 x 61 mm; with the bracket it sticks out 72 mm behind the deck
  floor top 26-40 mm above the ground (set by the bracket's slots)
  beacon pod 36 x 50 x 18 mm outside, 32 x 46 x 14 mm inside

CHECKED IN CAD (dropper.py, clearances.py)
  no part touches another at crank 0, 30, 60, 90, 120, 150, 180 deg, with and without
  pods; pin centred in the slot at every angle; pusher can lift 0.8 mm under the gibs and
  has 0.5 mm side play; crank to the gibs 2.3 mm at mid-stroke; crank to the servo 0.6 mm;
  every STL is a closed, valid solid.
  NOT checked on a real print. Depends on your parts: servo height (crank to gibs 2.3 mm:
  if the crank rubs, put washers under the servo tabs), horn shape (recess 7.8 mm hub,
  6.6 x 19 mm arm channel, 4.5 mm deep).

FILES
  stl/   printable parts       step/  same parts + DROPPER_assembly.step (Fusion/FreeCAD)
  img/   pictures              dropper.py  regenerates everything (CadQuery); every size
  is a parameter at the top (pod size, floor height, servo position...)
