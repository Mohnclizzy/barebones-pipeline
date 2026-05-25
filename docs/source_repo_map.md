# Source Repo Map

This repo is a stripped experiment pipeline copied from `odisi_ros2_repo`.

## Kept

- `odisi_msgs`: message definitions for ODiSI scans/status.
- `driver_node.py`: Luna ODiSI TCP stream into ROS 2.
- `omsp_client.py`, `parser.py`: networking and JSON parsing helpers for the driver.
- `linear_force.py`: main motor + force gauge + strain CSV experiment.
- `shape_model.py`, `calib_surface.py`: strain-to-shape math.
- `live_plot.py`, `live_plot_last30cm.py`: live strain plotting.
- `live_shape_plot.py`: live reconstructed shape plotting.
- `manual_motor_reset.py`: useful emergency/manual motor utility from the lab repo.

## Removed

- Vicon SDK/bridge.
- PicoSDK/thermocouple logging.
- Docker/Jazzy workflow.
- UDP bridge scripts.
- old rosbag and generated cache files.

The point is to give Mario a clean starting repo for running his own experiments without digging through every lab-side tool.
