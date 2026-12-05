#!/bin/bash
# Writer on the 4WD robot - OUR measured values (copy to ~/start_robot.sh on the Pi, chmod +x).
# Every value is explained in docs/03_hardware_guides/Writer_robot_bring-up_guide_v3_Pi4_ESP32_IMU.pdf (Part 7.1).
#   wheel_separation : only sets how hard the wheels push on a turn (the heading comes from the IMU).
#                      Calibrate: teleop turn 0.5, read "w" in /writer/base_status,
#                      new = old x 0.5 / w  (a skid-steer robot needs a value well above its track).
#   wheel_radius     : NOT the real wheel (0.0325): no wheel sensors, so it scales command -> motor power.
#                      0.086 makes a 0.32 m/s command give the power at which the robot really drives
#                      0.32 m/s (measured 5 Dec), so /odom matches reality. Check: 1 m teleop at speed 0.32.
#   us_stop_mm       : forward stop distance of the ultrasonic sensor (default in the ESP32: 120).
#   Add use_imu_heading:=false only if the IMU is missing.
#   For mapping over a slow Wi-Fi, a lighter camera helps: cam_width:=320 cam_height:=240 cam_fps:=5
ros2 launch writer_hw robot.launch.py \
  ticks_per_rev:=1000 wheel_radius:=0.086 wheel_separation:=0.277 max_wheel_speed:=0.50 \
  battery_cells:=3 lidar_model:=X2 lidar_baud:=0 lidar_x:=0.13 lidar_z:=0.13 lidar_yaw:=0.0 \
  body_l:=0.41 body_w:=0.24 body_h:=0.125 body_z:=0.04 track:=0.277 wheelbase:=0.18 \
  cam_x:=0.18 cam_z:=0.15 cam_width:=640 cam_height:=480 hfov_rad:=1.05 \
  us_x:=0.20 us_z:=0.05 imu_x:=0.0 imu_z:=0.08 \
  lcd_cols:=16 lcd_rows:=2 temp_alarm_c:=45 us_stop_mm:=200 "$@"
