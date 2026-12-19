# MuJoCo 2-Link Leg & ROS 2 Jazzy Bridge

Physics-based 2-link biomechanical leg simulation built in **MuJoCo 4.2.0** (Ubuntu 24.04 / WSL2) with PD motor control, a virtual shin-mounted IMU, 100 Hz CSV logging, and a live bridge to **ROS 2 Jazzy**.

## Results

![MuJoCo Leg Joint Angles & Virtual Shin IMU](imu_plot.png)

## Files

- `leg.xml` — MJCF 2-link leg model (`hip_joint`, `knee_joint`), PD position actuators, and virtual shin `<accelerometer>` + `<gyro>` sensors
- `run_leg.py` — Interactive viewer running sinusoidal PD swing control with live IMU printouts
- `log_leg_imu.py` — Headless 10-second simulation logging joint angles and IMU data at 100 Hz to `imu_log.csv`
- `plot_imu.py` — Generates the 3-panel waveform chart (`imu_plot.png`) from `imu_log.csv`
- `mujoco_ros_bridge.py` — Streams live MuJoCo physics data to ROS 2 (`/imu/data` at 100 Hz, `/joint_states` at 50 Hz)

## Quick Start

**Pure MuJoCo:**
~~~bash
source ~/mujoco_env/bin/activate
python run_leg.py
~~~

**MuJoCo → ROS 2 Jazzy Bridge:**
~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export PYTHONPATH="$PYTHONPATH:$HOME/mujoco_env/lib/python3.12/site-packages"
python3 mujoco_ros_bridge.py
~~~
