# we're Servo-licious

Robot Initialisation Procedure:
T1:
ssh -X wolfsonbot@10.0.0.40
wolfsonbot
roscore

T2:
ssh -X wolfsonbot@10.0.0.40
wolfsonbot
roslaunch open_manipulator_controller open_manipulator_controller.launch usb_port:=/dev/ttyACM0 baud_rate:=1000000

T3: (CAMERA)
ssh -X wolfsonbot@10.0.0.40
wolfsonbot
roslaunch usb_cam usb_cam-test.launch

T4: 
ssh -X wolfsonbot@10.0.0.40
wolfsonbot
roslaunch open_manipulator_control_gui open_manipulator_control_gui.launch

T5: (CUBE SPOTTER)
ssh -X wolfsonbot@10.0.0.40
wolfsonbot
rosrun cube_spotter cube_spotter_node.py

T6: (CUBE TRACKER)
ssh -X wolfsonbot@10.0.0.40
wolfsonbot
rosrun cube_spotter cube_tracker_node.py
