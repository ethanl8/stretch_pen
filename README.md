Recalibrate robot:  
stretch_free_robot_process.py  
stretch_robot_home.py  

In 3 different terminal windows run:  
ros2 launch stretch_core stretch_driver.launch.py  
ros2 launch realsense2_camera rs_launch.py  
python3 offer_pen.py  

# Stretch pen offering demo

This ROS 2 node uses YOLO to detect a person in Stretch’s color camera, adjust the pen height based on their apparent size, and say “Please take a pen.”

## Setup

These commands assume Ubuntu, ROS 2 Humble, and a configured Stretch driver and camera. Place `requirements.txt` and `yolov8n-pose.pt` beside `offer_pen.py`. From that directory, run:

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash  # Adjust to your Stretch workspace
sudo apt install ros-humble-cv-bridge ros-humble-control-msgs ros-humble-trajectory-msgs
python3 -m pip install -r requirements.txt
sudo apt install espeak-ng  # Optional speech
```

## Run the demo

### Recalibrate the robot

Clear the robot’s workspace. Run these commands in order and wait for homing to finish.

```bash
stretch_free_robot_process.py
stretch_robot_home.py
```

### Start the demo in three terminals

Source ROS 2 and the Stretch workspace in each terminal if needed. Keep the first two commands running.

**Terminal 1 — Stretch driver**

```bash
ros2 launch stretch_core stretch_driver.launch.py
```

**Terminal 2 — RealSense camera**

```bash
ros2 launch realsense2_camera rs_launch.py
```

**Terminal 3 — Pen offering**

Once the driver and camera are ready, position the pen at the preset grasp location and keep hands clear. **Stretch moves automatically at startup and pauses only one second before closing the gripper.** Run this from the script directory.

```bash
python3 offer_pen.py
```

Wait for `At reset position. Waiting for a person...`, then step into view.

Press Ctrl+C to exit. This does not explicitly cancel a motion already in progress.

## Demo phases

| Phase | What to expect |
| --- | --- |
| Grasp | Stretch raises the open gripper, rotates the wrist, closes on the pen, and lowers to 0.60 m. |
| Search | The camera looks for the largest person detection that meets the size and confidence thresholds. |
| Offer | Stretch adjusts the lift to 0.60–1.00 m and speaks. The gripper stays closed. |
| Wait | Step out of view. Stretch checks every 3 seconds and resumes searching in place after 4 seconds without a qualifying detection. |

Stretch cannot tell whether someone took the pen. To repeat the grasp, stop the node, reset the pen, and restart the demo.

## Troubleshooting

- **No motion** — Check for an action server with `ros2 action info /stretch_controller/follow_joint_trajectory`.
- **No detection** — Verify the stream with `ros2 topic hz /camera/camera/color/image_raw`. At 640 × 480, the default area threshold exceeds the entire frame. Try the following starting value:

  ```bash
  python3 offer_pen.py --ros-args -p person_area_threshold:=100000.0
  ```

- **No speech** — Run `espeak-ng "Please take a pen."` on the computer running the node to check audio.
- **Trajectory failed** — Check the controller error and robot position before restarting.

  ```

- **No speech** — Run `espeak-ng "Please take a pen."` on the computer running the node to check audio.
- **Trajectory failed** — Check the controller error and robot position before restarting.
