# Barebones ODiSI Experiment Pipeline

This is the minimal experiment pipeline pulled from the real `odisi_ros2_repo`.
It keeps only the pieces needed to run a basic Luna ODiSI experiment:

- stream Luna ODiSI data into ROS 2 as `/odisi/scan`
- show live strain and live shape plots
- run the motor + force gauge + ODiSI strain logger
- save experiment CSVs for later analysis

Target lab setup:

- Ubuntu 22.04
- ROS 2 Humble
- Luna ODiSI software streaming OMSP/TCP
- Force gauge on `/dev/ttyUSB0`
- Dynamixel motor on `/dev/ttyUSB1`

## Repo Map

```text
ros2_ws/src/odisi_msgs
  ROS message definitions for ODiSI scans/status.

ros2_ws/src/odisi_driver/odisi_driver/driver_node.py
  Luna TCP stream -> ROS topic /odisi/scan.

ros2_ws/src/odisi_driver/odisi_driver/linear_force.py
  Main experiment script: motor + force gauge + /odisi/scan -> CSV.

ros2_ws/src/odisi_driver/odisi_driver/shape_model.py
  Strain -> curvature/radius -> reconstructed 2D shape.

ros2_ws/src/odisi_driver/odisi_driver/live_plot_last30cm.py
  Live strain plot for the final 30 cm of the sensor.

ros2_ws/src/odisi_driver/odisi_driver/live_shape_plot.py
  Live reconstructed shape PNG output.
```

## Build Once On The Lab Laptop

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select odisi_msgs odisi_driver
source install/setup.bash
```

## Run A Normal Trial

Open separate terminals.

Terminal 1, start Luna driver:

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 launch odisi_driver odisi_driver.launch.py
```

Terminal 2, verify `/odisi/scan`:

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 topic echo /odisi/scan --once
```

Terminal 3, live strain:

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 run odisi_driver live_plot_last30cm --rate-hz 10
```

Terminal 4, actual force/motor/strain data collection:

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
python3 src/odisi_driver/odisi_driver/linear_force.py
```

The experiment CSV will be saved under:

```text
ros2_ws/data/trials/vertical_force_data_*.csv
```

Find the newest CSV:

```bash
find ~/Desktop/barebones-pipeline/ros2_ws/data/trials -name "vertical_force_data_*.csv" -printf "%T@ %p\n" | sort -n | tail -1
```

## What To Change For Your Own Experiment

Start by editing only these:

- `linear_force.py`: motor speed, max force, trial loop, output naming
- physical setup: contact material, obstacle, tube/channel, force gauge placement
- trial labels: rename copied CSVs after each run

Do not edit the Luna driver unless the ODiSI stream format changes.
