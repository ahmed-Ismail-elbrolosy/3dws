# Project Installation and Setup Guide

This guide provides step-by-step instructions to set up, build, and run the project (including both the ROS 2 workspace and the Python virtual environment tools).

## 1. Prerequisites
Ensure you have the following installed on your Ubuntu/Linux system:
* **ROS 2** (e.g., Humble, Iron, or Jazzy)
* **Python 3** and `python3-venv`
* **colcon** build tools (`sudo apt install python3-colcon-common-extensions`)
* Git

## 2. Setting Up the Python Virtual Environment
Some standalone computer vision tools (like calibration, disparity mapping, etc.) reside in the `rtab/` directory and require specific Python dependencies.

1. **Navigate to the workspace root**:
   ```bash
   cd /home/som3a-station/prjs/ROV/3d_ws
   ```

2. **Create a virtual environment** (if not already created):
   ```bash
   python3 -m venv .venv
   ```

3. **Activate the virtual environment**:
   ```bash
   source .venv/bin/activate
   ```

4. **Install Python dependencies**:
   ```bash
   pip install -r requirements.txt
   ```

## 3. Building the ROS 2 Workspace
The core SLAM and ROV packages (`rtabmap`, `rtabmap_ros`, `rov_vslam`) are built using `colcon`.

1. **Install ROS dependencies** (rosdep):
   ```bash
   sudo rosdep init
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   ```

2. **Build the workspace**:
   Make sure you have sourced your ROS 2 installation first (e.g., `source /opt/ros/humble/setup.bash`).
   ```bash
   colcon build --symlink-install
   ```
   > *Note: By appending `--cmake-args -DCMAKE_BUILD_TYPE=Release`, you can build RTAB-Map and other nodes for optimized performance.*

## 4. Running the Project

### Sourcing the Environment
Whenever you open a new terminal, you must source the workspace to use the ROS packages, and activate the virtual environment if running the standalone Python scripts.

```bash
# Sourcing ROS workspace
source install/setup.bash

# Activating Python virtual environment
source .venv/bin/activate
```

### Running the Python Utilities (in `rtab/`)
Ensure the virtual environment is currently active (`source .venv/bin/activate`).
Move into the `rtab/` folder where standalone scripts like frame cleaning, calibration, and disparity mapping are located.

```bash
cd rtab/
# Example 1: Calibrate Camera
python calibrate_the_cam.py

# Example 2: Run Disparity Map
python disparity_map.py
```

### Running the ROS Nodes
Ensure the `install/setup.bash` file is sourced.
You can then run the launch files for `rov_vslam` or `rtabmap_ros`.

```bash
# Example
ros2 launch rov_vslam <your_launch_file.launch.py>
```

## Useful Commands / Troubleshooting
* To clean the build artifacts, simply remove the `build/`, `install/`, and `log/` directories before recompiling:
  ```bash
  rm -rf build/ install/ log/
  ```
* Ensure you don't install ROS 2 global packages into the `.venv` as they might conflict if you haven't set paths correctly. Always stick to the `requirements.txt` for the Python standalone environment.
