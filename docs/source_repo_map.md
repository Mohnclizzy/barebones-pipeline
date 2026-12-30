# Pipeline components

This repository contains the strain, force and motion components of `odisi_ros2_repo`. It supports a single experiment workflow from sensor acquisition through CSV export and shape reconstruction.

## Included components

| Source | Role |
| --- | --- |
| [`odisi_msgs`](../ros2_ws/src/odisi_msgs/msg) | Defines scan and status messages. |
| [`omsp_client.py`](../ros2_ws/src/odisi_driver/odisi_driver/omsp_client.py) and [`parser.py`](../ros2_ws/src/odisi_driver/odisi_driver/parser.py) | Read the TCP stream and parse ODiSI messages. |
| [`driver_node.py`](../ros2_ws/src/odisi_driver/odisi_driver/driver_node.py) | Publishes scans and status updates to ROS 2. |
| [`linear_force.py`](../ros2_ws/src/odisi_driver/odisi_driver/linear_force.py) | Combines motor position, force gauge readings and strain in a trial CSV. |
| [`shape_model.py`](../ros2_ws/src/odisi_driver/odisi_driver/shape_model.py) and [`calib_surface.py`](../ros2_ws/src/odisi_driver/odisi_driver/calib_surface.py) | Convert strain to curvature and reconstruct the fiber centerline. |
| [`live_plot.py`](../ros2_ws/src/odisi_driver/odisi_driver/live_plot.py) and [`live_plot_last30cm.py`](../ros2_ws/src/odisi_driver/odisi_driver/live_plot_last30cm.py) | Display strain across the fiber or its final 30 cm. |
| [`live_shape_plot.py`](../ros2_ws/src/odisi_driver/odisi_driver/live_shape_plot.py) | Plots the reconstructed shape. |
| [`manual_motor_reset.py`](../ros2_ws/src/odisi_driver/odisi_driver/manual_motor_reset.py) | Provides the original lab's manual motor reset utility. |

## Components outside this pipeline

The original project's Vicon bridge, PicoSDK thermocouple logger, Docker and ROS 2 Jazzy setup, UDP bridge, recorded bags and generated caches are excluded.

See the [offline shape example](../README.md#try-the-shape-model-without-hardware) or the [lab workflow](lab_trial_steps.md).
