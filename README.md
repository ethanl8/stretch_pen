# Stretch pen offering demo

This ROS 2 node uses YOLO to detect a person through Stretch’s head-mounted camera, adjust the pen height based on their apparent size, and say “Please take a pen.”

Tested on Stretch RE1, RE2, and Stretch 3 (SE3).

Demo:

https://github.com/user-attachments/assets/5dfd60de-2208-4019-8710-67d2b0aa58bd

## Setup

These instructions assume Ubuntu 22.04, ROS 2 Humble, and a Stretch robot with the Stretch ROS 2 driver and RealSense camera packages already configured.

### 1. Clone the repository

Run these commands on the robot. If you already have a checkout, run only `cd ~/stretch_pen`.

```bash
cd ~
git clone https://github.com/ethanl8/stretch_pen.git
cd stretch_pen
```

### 2. Install dependencies

```bash
sudo apt update
sudo apt install ros-humble-cv-bridge ros-humble-control-msgs ros-humble-trajectory-msgs ros-humble-sensor-msgs
python3 -m pip install ultralytics
```

On a shared robot, skip the pip command if Ultralytics already works. Installing it can change the NumPy and OpenCV versions used by other projects.

For optional speech output, install eSpeak NG.

```bash
sudo apt install espeak-ng
```

## Run the demo

### Recalibrate the robot (if necessary)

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
ros2 launch stretch_core d435i_basic.launch.py
```

**Terminal 3 — Pen offering**

Once the driver and camera are ready, position the pen at the preset grasp location and keep hands clear. **Stretch moves automatically at startup and pauses only one second before closing the gripper.** Run this from the script directory.

```bash
cd ~/stretch_pen
python3 offer_pen.py
```

Wait for `At reset position. Waiting for a person...`, then step into view.

Press Ctrl+C to exit. This does not explicitly cancel a motion already in progress.

## Demo phases

| Phase | What to expect |
| --- | --- |
| Grasp | Stretch raises the open gripper, rotates the wrist, closes on the pen, and lowers to 0.60 m. |
| Search | The camera looks for the largest person detection that meets the size and confidence thresholds. |
| Offer | Stretch adjusts the lift to 0.60–1.00 m (based on detected height) and speaks. |
| Wait | Step out of view. Stretch checks every 3 seconds and resumes searching in place after 4 seconds without a qualifying detection. |

## Troubleshooting

- **ROS 2 Environment** — If your terminal does not automatically load ROS 2 and the Stretch workspace, run the following commands in each terminal. Adjust the workspace path if necessary.
  
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ament_ws/install/setup.bash
  ```

  The demo runs directly from `~/stretch_pen`. You can leave the existing ROS workspace in place and skip `colcon build`.

- **YOLO model**

    Ultralytics can download `yolov8n-pose.pt` on the first run if the robot has internet access. For offline use, download **YOLOv8n-pose** from the [Ultralytics YOLOv8 pose models](https://docs.ultralytics.com/models/yolov8/) and place `yolov8n-pose.pt` beside `offer_pen.py`.

- **RealSense Camera Error** — If `d435i_basic.launch.py` is unavailable, try the following alternative. On robots with multiple cameras, verify that the D435i head camera is selected.
    
  ```bash
  ros2 launch realsense2_camera rs_launch.py
  ```

- **No motion** — Check for an action server with `ros2 action info /stretch_controller/follow_joint_trajectory`.
- **No detection** — Verify the active camera topic using `ros2 topic list | grep '/color/image_raw$'`, then check its publishing rate using `ros2 topic hz <topic_name>`. At 640 × 480, the default area threshold exceeds the entire frame. Try the following starting value.
  
  ```bash
  python3 offer_pen.py --ros-args -p person_area_threshold:=100000.0
  ```

- **No speech** — Run `espeak-ng "Please take a pen."` on the computer running the node to check audio.
- **Trajectory failed** — Check the controller error and robot position before restarting.
- **NumPy compatibility error** — If `cv_bridge` or PyTorch reports `_ARRAY_API not found`, install NumPy 1.26.4 locally within the project directory.

  ```bash
  cd ~/stretch_pen
  python3 -m pip install --target .deps "numpy==1.26.4"
  ```

  The script automatically loads dependencies from `.deps` without modifying the system-wide installation.
