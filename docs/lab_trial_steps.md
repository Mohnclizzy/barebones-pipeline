# Lab Trial Steps

Use these steps when you just want to collect a normal force/motor/strain run.

## 1. Build

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select odisi_msgs odisi_driver
source install/setup.bash
```

## 2. Check Devices

```bash
ls /dev/ttyUSB*
python3 ../scripts/check_force_gauge.py --port /dev/ttyUSB0
```

Expected defaults:

```text
/dev/ttyUSB0 = force gauge
/dev/ttyUSB1 = Dynamixel motor
```

## 3. Start Driver

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 launch odisi_driver odisi_driver.launch.py
```

## 4. Verify Stream

```bash
cd ~/Desktop/barebones-pipeline/ros2_ws
source setup_workspace.sh THE_LUNA_IP
ros2 topic echo /odisi/scan --once
```

If this prints `positions_m` and `strain_microstrain`, Luna is connected.

## 5. Live Plot

```bash
ros2 run odisi_driver live_plot_last30cm --rate-hz 10
```

## 6. Run Experiment

Only run this when the physical rig is safe.

```bash
python3 src/odisi_driver/odisi_driver/linear_force.py
```

## 7. Find Output

```bash
../scripts/find_latest_csv.sh
```
