LIVING MAP - WRITER PROTOTYPE KIT (real hardware)                    15 Nov 2026
================================================================================
Follow the guide "Writer prototype: step-by-step bring-up guide (Pi 3 + Pico)".

pico/main.py              MicroPython firmware for the Raspberry Pi Pico
                          (motors, encoders, speed control, servo, gas, watchdog)
tools/pico_test.py        bench tests, run on the Pi:  python3 pico_test.py
writer_hw/                ROS 2 package (copy to ~/ros2_ws/src on the Pi AND the laptop)
  writer_hw/base_bridge.py   /cmd_vel -> Pico, Pico -> /odom + TF, /trapdoor_cmd -> servo,
                             gas -> /writer/air
  writer_hw/gas_events.py    gas alarms -> /writer/events + /writer/hazard (GAS beacons)
  writer_hw/radio_tx.py      /writer/beacon_record -> robot radio (TX) -> beacons -> gateways
  launch/robot.launch.py     on the Pi:   ros2 launch writer_hw robot.launch.py
  launch/laptop.launch.py    on the laptop: ros2 launch writer_hw laptop.launch.py
  config/slam_real.yaml      slam_toolbox, scan matching on
  config/explorer_real.yaml  frontier_explorer settings for the small robot
  urdf/writer_real.urdf.xacro  frames: base_footprint, base_link, lidar_link, camera_link
  udev/99-living-map.rules   fixed names /dev/pico, /dev/rplidar, /dev/robot_radio

Topics are the same as in the simulation (writer_robot package), so frontier_explorer
and beacon_drop_node run UNCHANGED:  /cmd_vel /odom /scan /map /trapdoor_cmd
/writer/events /writer/hazard /writer/beacon_dropped /writer/beacon_record

Not tested on real hardware yet (written 15 Nov). Syntax checked; the Pico speed
loop was checked against a motor model. Measure ticks_per_rev, MAX_TPS,
wheel_radius, wheel_separation and lidar_z on YOUR robot (guide Parts 5 and 6).
