Lidar:rslidar 
Camera: 6*GMSL camera

STEP:
1 source devel/setup.bash
2 roslaunch rslidar_sdk start.launch

NEW TERMINAL:
3 ./build/gmsl_camera_lidar_capture/cameras_sdk_demo  -m 6 -s 1920x1536 -n 6-0 -b 0x3F-0x00

test:
imu:   roslaunch ins570d-ros-driver ins570d.launch