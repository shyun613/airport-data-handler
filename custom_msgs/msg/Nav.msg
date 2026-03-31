##==============================================================================
## 1. purpose: Navigation-related integrated message
## 2. published by: nav_integrator_kiapi_node
## 3. maintainer: gmoh@thordrive.ai (Gyumin Oh)
## 4. description: vehicle coordinate
##                 - x: forward
##                 - y: left
##                 - z: up
##==============================================================================

std_msgs/Header header

float64 lat          # latitude (-90~90)[deg]
float64 lon          # longitude (-180~180)[deg]
float64 alt          # altitude [m]
float64 roll         # 6D pose in vehicle coordinate (-90~90)[deg]
float64 pitch        # 6D pose in vehicle coordinate (-90~90)[deg]
float64 yaw          # 6D pose in vehicle coordinate (0~360)[deg]
float64 v_north      # north direction speed [m/s]
float64 v_east       # east direction speed [m/s]
float64 v_down       # down direction speed [m/s]
float64 accel_x      # x direction acceleration [m/s^2]
float64 accel_y      # y direction acceleration [m/s^2]
float64 accel_z      # z direction acceleration [m/s^2]
float64 roll_rate    # roll angular velocity [deg/s]
float64 pitch_rate   # pitch angular velocity [deg/s] 
float64 yaw_rate     # yaw angular velocity [deg/s]
float64 speed        # vehicle speed (0~182.04)[m/s]
float64 velocity     # vehicle velocity (-182.04~182.04)[m/s]
float64 sw_angle     # vehicle steering wheel angle in clockwise (-460~460)[deg]
uint8 gear           # vehicle gear state
                     # 1: P
                     # 2: R
                     # 3: N
                     # 4: D
                     # 5: M
