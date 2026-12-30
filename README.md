# Fiber-optic strain sensing with ROS 2

This experiment pipeline streams distributed strain measurements from a Luna ODiSI, reconstructs the fiber's shape in 2D, and logs strain alongside force and motor position. It brings together a ROS 2 driver, a serial force gauge and a Dynamixel actuator.

![A synthetic strain profile along 300 mm of fiber and the corresponding reconstructed centerline.](docs/synthetic-shape.png)

## Try the shape model without hardware

The example below uses 301 synthetic measurements along 300 mm of fiber. It runs with NumPy alone and does not connect to any devices. From the repository root, run `python -m pip install numpy` in a virtual environment, then try this in Python.

```python
import numpy as np
from ros2_ws.src.odisi_driver.odisi_driver.shape_model import (
    curvature_to_shape, strains_to_radius_mm,
)

s = np.linspace(0, 0.30, 301)                # distance along the fiber in m
strain = 800 * np.sin(2 * np.pi * s / 0.30)  # microstrain
radius = strains_to_radius_mm(strain)
xy = curvature_to_shape(radius, strain, s)
print(np.round(1000 * xy[-1], 1))           # endpoint in mm
```

The endpoint is approximately **(287.7, 71.9) mm**. The [shape model](ros2_ws/src/odisi_driver/odisi_driver/shape_model.py) maps strain magnitude to radius using separate power laws for positive and negative strain. It uses the sign to set the bend direction and integrates along the fiber. The figure illustrates this calculation with synthetic input. It does not measure sensor accuracy.

## What the lab pipeline records

| Stage | Input | Output |
| --- | --- | --- |
| [Driver](ros2_ws/src/odisi_driver/odisi_driver/driver_node.py) | Luna OMSP stream over TCP | `/odisi/scan` messages |
| [Strain viewer](ros2_ws/src/odisi_driver/odisi_driver/live_plot_last30cm.py) | Strain versus position | Live plot of the final 30 cm |
| [Shape viewer](ros2_ws/src/odisi_driver/odisi_driver/live_shape_plot.py) | Distributed strain | Reconstructed shape plot |
| [Trial logger](ros2_ws/src/odisi_driver/odisi_driver/linear_force.py) | Force gauge, motor position and latest scan | CSV with time, force (N), position (mm) and strain (µε) by gauge position |

The logger builds the CSV columns from the first sample. Confirm that a scan is available before starting a trial so the header includes the strain positions.

This repository contains a subset of `odisi_ros2_repo`. The [source map](docs/source_repo_map.md) documents which components were retained. See the [lab notes](docs/lab_trial_steps.md) for the original workflow.

## Lab setup

- Ubuntu 22.04
- ROS 2 Humble
- Luna ODiSI software streaming OMSP/TCP
- Force gauge on `/dev/ttyUSB0`
- Dynamixel motor on `/dev/ttyUSB1`

### Build the workspace

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select odisi_msgs odisi_driver
source install/setup.bash
```

### Run a trial

The commands assume the repository is at `~/Desktop/barebones-pipeline`. Adjust that path and replace `THE_LUNA_IP` with the instrument host. Use a separate terminal for each step.

**Terminal 1** starts the Luna driver.

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 launch odisi_driver odisi_driver.launch.py
```

**Terminal 2** checks for a scan.

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 topic echo /odisi/scan --once
```

**Terminal 3** displays live strain.

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 run odisi_driver live_plot_last30cm --rate-hz 10
```

**Terminal 4 starts motor motion.** Review the trial settings and follow your lab's operating procedure before running the logger.

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
python3 src/odisi_driver/odisi_driver/linear_force.py
```

A trial started from `ros2_ws` writes the following file relative to the repository root.

```text
ros2_ws/data/trials/vertical_force_data_*.csv
```

Use the timestamp to find the newest CSV.

```bash
find ~/Desktop/barebones-pipeline/ros2_ws/data/trials -name "vertical_force_data_*.csv" -printf "%T@ %p\n" | sort -n | tail -1
```

### Experiment settings

The [logger](ros2_ws/src/odisi_driver/odisi_driver/linear_force.py) defines motor speed, maximum force, the trial loop and output naming. Record the contact material, obstacle geometry, channel and gauge placement with each trial. Keep the driver unchanged unless the ODiSI stream format changes.
