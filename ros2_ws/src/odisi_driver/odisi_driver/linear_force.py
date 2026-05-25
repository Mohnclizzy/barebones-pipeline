from dynamixel_sdk import *  # Uses Dynamixel SDK library
import tkinter as tk
from tkinter import font as tkFont
import threading
import time
import os
import serial
# import pyvisa
import csv
from datetime import datetime
import numpy as np

# ROS 2 imports
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import MultiThreadedExecutor
from odisi_msgs.msg import OdisiScan
# -------------------- CONFIGURATIONS --------------------

# Dynamixel motor settings
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
ADDR_OPERATING_MODE = 11
ADDR_PRESENT_POSITION = 132
ADDR_PROFILE_VELOCITY = 112
ADDR_PROFILE_ACCELERATION = 108
PROTOCOL_VERSION = 2.0
BAUDRATE = 115200
# BAUDRATE = 57600
DEVICENAME = '/dev/ttyUSB1'
TORQUE_ENABLE = 1
TORQUE_DISABLE = 0
EXTENDED_POSITION_CONTROL_MODE = 4
DXL_ID_LARGER = 0
MIN_POSITION = -1_000_000
MAX_POSITION = 1_000_000
POSITION_INCREMENT = 1024

v_target = 1000
a_target = 0

# Force gauge settings
FORCE_GAUGE_PORT = '/dev/ttyUSB0'
FORCE_GAUGE_BAUDRATE = 115200
COMMAND_REQUEST_FORCE = b'?C\r'

# CSV file with seconds and milliseconds in filename
DATA_FOLDER = "data/trials/"
DATA_FILE = f"vertical_force_data_{datetime.now().strftime('%Y%m%d_%H-%M-%S')}.csv"
DATA_FILE = DATA_FOLDER + DATA_FILE
# Global variables to track CSV header creation
_csv_header_written = False
_csv_positions = []

# Integration settings
ENABLE_STRAIN_LOGGING = True
STRAIN_TOPIC = "/odisi/scan"
LOG_INTERVAL_SECONDS = 0.05  # How often to log data (seconds)
MOTOR_MOVE_WAIT_TIME = 1  # How long to wait at each position (seconds)
# Control table addresses
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_OPERATING_MODE = 11
ADDR_PROFILE_VELOCITY = 112
ADDR_PROFILE_ACCELERATION = 108

# Velocity and Acceleration
v_target = 10
VELOCITY_QUICK = 3000
VELOCITY_SLOW = 25
# ^ Originally 1000
a_target = 100

# Protocol version
PROTOCOL_VERSION = 2.0

# Default settings
DXL_ID = 0
# BAUDRATE = 57600


TORQUE_ENABLE = 1
TORQUE_DISABLE = 0
EXTENDED_POSITION_CONTROL_MODE = 4

# Position limits
MIN_POSITION = -1_000_000
MAX_POSITION = 1_000_000
SOFTMAX_POSITION = 32000
MAX_FORCE = 1

STARTING_POSITION = 0

# Position increment
class ForceGaugeReader:
    def __init__(self, port, baudrate):
        self.ser = serial.Serial(port, baudrate=baudrate, timeout=1)

    def get_force_reading(self):
        self.ser.write(COMMAND_REQUEST_FORCE)
        time.sleep(0.1)
        return self.ser.readline().decode('utf-8').strip()

    def close(self):
        self.ser.close()


class OdisiStrainReader(Node):
    def __init__(self):
        super().__init__("strain_reader")

        # QoS: newest-only from DDS (same as live_plot.py)
        qos = QoSProfile(depth=1)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.create_subscription(OdisiScan, STRAIN_TOPIC, self._scan_callback, qos)

        # Thread safety
        self._lock = threading.Lock()
        self._latest_strain_data = {}  # Dict[channel, (positions, strains)]

    def _scan_callback(self, msg: OdisiScan):
        """Callback for OdisiScan messages"""
        if not msg.strain_microstrain:
            return

        with self._lock:
            self._latest_strain_data[msg.channel] = {
                'positions': list(msg.positions_m),
                'strains': list(msg.strain_microstrain),
                'sensor_id': msg.sensor_id,
                'timestamp': time.time()
            }

    def get_latest_strain_data(self):
        """Get the latest strain data for all channels"""
        with self._lock:
            return dict(self._latest_strain_data)

    def get_raw_strain_data(self):
        """Get the raw strain data with positions for CSV logging"""
        with self._lock:
            if not self._latest_strain_data:
                return {}

            # Return the raw data for all channels
            raw_data = {}
            for channel, data in self._latest_strain_data.items():
                raw_data[channel] = {
                    'positions': data['positions'],
                    'strains': data['strains'],
                    'sensor_id': data['sensor_id'],
                    'timestamp': data['timestamp']
                }
            return raw_data
    def get_zerod_strain_data(self, initial_strain):
        raw_strains = self.get_raw_strain_data()
        zerod_strain = raw_strains.copy()
        # print(raw_strains)
        first_channel = next(iter(raw_strains.keys()))
        data = np.array(raw_strains[first_channel].get('strains', []))
        data0 = np.array(initial_strain[first_channel].get('strains', []))
        zerod_strain[first_channel]['strains'] = (data-data0).tolist()
        return zerod_strain

# -------------------- CSV FILE FUNCTIONS --------------------

def initialize_csv_header(strain_data):
    """Initialize CSV with dynamic header based on first strain data received"""
    global _csv_header_written, _csv_positions

    if _csv_header_written:
        return

    with open(DATA_FILE, mode='w', newline='') as file:
        writer = csv.writer(file)

        # Base header columns
        header = [
            "Time (s.ms)",
            "Force_gauge (N)",
            "Linear_position (mm)",
        ]

        # Extract positions from first channel to create column headers
        if strain_data:
            first_channel = next(iter(strain_data.keys()))
            data = strain_data[first_channel]
            positions = data.get('positions', [])

            # Store positions for consistent ordering
            _csv_positions = positions.copy()

            # Add position-based columns (positions as headers, strain values as data)
            for pos in positions:
                header.append(f"strain_{pos:.4f}m (µε)")

        writer.writerow(header)
        _csv_header_written = True


def save_data_to_csv(timestamp, force, linear_position, strain_data=None):
    global _csv_header_written, _csv_positions

    # Initialize header if this is the first time and we have strain data
    if not _csv_header_written and strain_data:
        initialize_csv_header(strain_data)
    elif not _csv_header_written:
        # Initialize empty header if no strain data
        initialize_csv_header(None)

    with open(DATA_FILE, mode='a', newline='') as file:
        writer = csv.writer(file)

        # Start with base data
        row = [timestamp, force, linear_position]

        if strain_data:
            # Handle data
            first_channel = next(iter(strain_data.keys()))
            data = strain_data[first_channel]
            positions = data.get('positions', [])
            strains = data.get('strains', [])
            sensor_id = data.get('sensor_id', '')


            # Create a mapping from position to strain value
            pos_to_strain = {}
            for pos, strain in zip(positions, strains):
                pos_to_strain[pos] = strain

            # Add strain values in the order of the header positions
            for pos in _csv_positions:
                if pos in pos_to_strain:
                    row.append(pos_to_strain[pos])
                else:
                    row.append('')  # Empty if no data for this position
        else:
            # Fill all strain columns with empty values
            for _ in _csv_positions:
                row.append('')

        writer.writerow(row)


def initialize_csv():
    """Placeholder function - actual initialization happens dynamically"""
    global _csv_header_written
    os.makedirs(DATA_FOLDER, exist_ok=True)
    _csv_header_written = False

class DynamixelController:
    def __init__(self):
        self.lock = threading.Lock()
        try:
            # Initialize PortHandler and PacketHandler
            self.portHandler = PortHandler(DEVICENAME)
            self.packetHandler = PacketHandler(PROTOCOL_VERSION)

            # Open port
            if self.portHandler.openPort():
                print("Succeeded to open the port")
            else:
                print("Failed to open the port")
                raise Exception("Unable to open port")

            # Set port baudrate
            if self.portHandler.setBaudRate(BAUDRATE):
                print("Succeeded to change the baudrate")
            else:
                print("Failed to change the baudrate")
                raise Exception("Unable to change baudrate")

            # Disable torque before changing operating mode
            self.disable_torque()
            print("Dynamixel torque disabled")

            # Set operating mode to Extended Position Control Mode
            self.set_operating_mode(EXTENDED_POSITION_CONTROL_MODE)
            print("Operating mode set to Extended Position Control Mode")

            # Re-enable torque
            self.enable_torque()
            print("Dynamixel torque enabled")

            # Set Profile Velocity and Acceleration
            self.set_profile_velocity(v_target)  # Adjust as needed
            self.set_profile_acceleration(a_target)  # Adjust as needed

        except Exception as e:
            print(f"Initialization Error: {e}")
            self.cleanup()
            raise

    def enable_torque(self):
        with self.lock:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
                self.portHandler, DXL_ID, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)
        if dxl_comm_result != COMM_SUCCESS:
            raise Exception(f"Failed to enable torque: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            raise Exception(f"Dynamixel error while enabling torque: {self.packetHandler.getRxPacketError(dxl_error)}")

    def disable_torque(self):
        with self.lock:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
                self.portHandler, DXL_ID, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
        if dxl_comm_result != COMM_SUCCESS:
            raise Exception(f"Failed to disable torque: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            raise Exception(f"Dynamixel error while disabling torque: {self.packetHandler.getRxPacketError(dxl_error)}")

    def set_operating_mode(self, mode):
        with self.lock:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
                self.portHandler, DXL_ID, ADDR_OPERATING_MODE, mode)
        if dxl_comm_result != COMM_SUCCESS:
            raise Exception(f"Failed to set operating mode: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            raise Exception(f"Dynamixel error while setting operating mode: {self.packetHandler.getRxPacketError(dxl_error)}")

    def cleanup(self):
        if hasattr(self, 'portHandler') and self.portHandler.is_open:
            with self.lock:
                self.portHandler.closePort()

    def set_profile_velocity(self, velocity):
        with self.lock:
            dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
                self.portHandler, DXL_ID, ADDR_PROFILE_VELOCITY, velocity)
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Failed to set profile velocity: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error while setting profile velocity: {self.packetHandler.getRxPacketError(dxl_error)}")

    def set_profile_acceleration(self, acceleration):
        with self.lock:
            dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
                self.portHandler, DXL_ID, ADDR_PROFILE_ACCELERATION, acceleration)
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Failed to set profile acceleration: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error while setting profile acceleration: {self.packetHandler.getRxPacketError(dxl_error)}")

    def set_goal_position(self, goal_position):
        with self.lock:
            # Enforce limits
            goal_position = max(min(goal_position, MAX_POSITION), MIN_POSITION)

            # Convert signed integer to unsigned 32-bit integer
            if goal_position < 0:
                goal_position = goal_position + (1 << 32)

            # Write goal position
            dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
                self.portHandler, DXL_ID, ADDR_GOAL_POSITION, int(goal_position))
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Failed to write goal position: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error while writing goal position: {self.packetHandler.getRxPacketError(dxl_error)}")
        else:
            print(f"Moving to position: {goal_position}")

    def get_present_position(self):
        with self.lock:
            dxl_present_position, dxl_comm_result, dxl_error = self.packetHandler.read4ByteTxRx(
                self.portHandler, DXL_ID, ADDR_PRESENT_POSITION)
            if dxl_comm_result != COMM_SUCCESS:
                print(f"Failed to read present position: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
                return None
            elif dxl_error != 0:
                print(f"Dynamixel error while reading present position: {self.packetHandler.getRxPacketError(dxl_error)}")
                return None

            # Convert unsigned 32-bit integer to signed integer
            if dxl_present_position > 0x7FFFFFFF:
                dxl_present_position -= (1 << 32)

        return dxl_present_position

    def stop(self):
        try:
            self.disable_torque()
            if self.portHandler.is_open:
                with self.lock:
                    self.portHandler.closePort()
        except Exception as e:
            print(f"Error during stop: {e}")

    def __del__(self):
        self.stop()

class DynamixelGUI:
    def __init__(self, controller):
        self.controller = controller
        self.root = tk.Tk()
        self.root.title("Dynamixel Controller")

        # Set the size of the window
        self.root.geometry('400x400')

        # Define custom fonts
        self.label_font = tkFont.Font(family='Helvetica', size=14)
        self.button_font = tkFont.Font(family='Helvetica', size=12)
        self.entry_font = tkFont.Font(family='Helvetica', size=12)

        # Position Entry
        self.position_label = tk.Label(self.root, text="Desired Position:", font=self.label_font)
        self.position_label.pack(pady=10)

        self.position_entry = tk.Entry(self.root, font=self.entry_font, width=20)
        self.position_entry.pack(pady=10)
        self.position_entry.bind("<Return>", self.on_enter_pressed)

        # Up and Down Arrow Buttons
        self.arrow_frame = tk.Frame(self.root)
        self.arrow_frame.pack(pady=10)

        self.up_button = tk.Button(self.arrow_frame, text="▲", command=self.increment_and_move,
                                   font=self.button_font, width=5, height=1)
        self.up_button.pack(side=tk.LEFT, padx=10)

        self.down_button = tk.Button(self.arrow_frame, text="▼", command=self.decrement_and_move,
                                     font=self.button_font, width=5, height=1)
        self.down_button.pack(side=tk.LEFT, padx=10)

        # Enter Button
        self.move_button = tk.Button(self.root, text="Enter", command=self.move_to_position,
                                     font=self.button_font, width=12, height=2)
        self.move_button.pack(pady=20)

        # Current Position Label
        self.current_position_label = tk.Label(self.root, text="Current Position: 0", font=self.label_font)
        self.current_position_label.pack(pady=10)

        # Velocity and Acceleration Entries
        self.velocity_label = tk.Label(self.root, text="Profile Velocity:", font=self.label_font)
        self.velocity_label.pack(pady=5)
        self.velocity_entry = tk.Entry(self.root, font=self.entry_font, width=20)
        self.velocity_entry.insert(0, str(v_target))
        self.velocity_entry.pack(pady=5)
        self.velocity_entry.bind("<Return>", self.on_velocity_entered)

        self.acceleration_label = tk.Label(self.root, text="Profile Acceleration:", font=self.label_font)
        self.acceleration_label.pack(pady=5)
        self.acceleration_entry = tk.Entry(self.root, font=self.entry_font, width=20)
        self.acceleration_entry.insert(0, str(a_target))
        self.acceleration_entry.pack(pady=5)
        self.acceleration_entry.bind("<Return>", self.on_acceleration_entered)

        # Update Labels periodically
        self.update_labels()

        # Bind keyboard events
        self.root.bind('<Up>', self.on_key_up)
        self.root.bind('<Down>', self.on_key_down)

        # Handle window close event
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)

    def on_enter_pressed(self, event):
        self.move_to_position()

    def increment_and_move(self):
        self.adjust_position_and_move(POSITION_INCREMENT)

    def decrement_and_move(self):
        self.adjust_position_and_move(-POSITION_INCREMENT)

    def on_key_up(self, event):
        self.adjust_position_and_move(POSITION_INCREMENT)

    def on_key_down(self, event):
        self.adjust_position_and_move(-POSITION_INCREMENT)

    def adjust_position_and_move(self, delta):
        try:
            current_position = self.controller.get_present_position()
            if current_position is None:
                tk.messagebox.showerror("Error", "Failed to read current position.")
                return

            new_position = current_position + delta

            # Enforce limits
            new_position = max(min(new_position, MAX_POSITION), MIN_POSITION)

            # Move the motor
            self.controller.set_goal_position(new_position)

            # Update the position entry field
            self.position_entry.delete(0, tk.END)
            self.position_entry.insert(0, str(new_position))
        except Exception as e:
            tk.messagebox.showerror("Error", f"Failed to move motor: {e}")

    def move_to_position(self):
        try:
            position = int(self.position_entry.get())
            if position < MIN_POSITION or position > MAX_POSITION:
                tk.messagebox.showerror("Error", f"Position must be between {MIN_POSITION} and {MAX_POSITION}")
                return

            # Move the motor
            self.controller.set_goal_position(position)
        except ValueError:
            tk.messagebox.showerror("Error", "Invalid position value")

    def on_velocity_entered(self, event):
        try:
            velocity = int(self.velocity_entry.get())
            if velocity < 0:
                tk.messagebox.showerror("Error", "Velocity must be non-negative")
                return

            self.controller.set_profile_velocity(velocity)
            print(f"Profile Velocity set to: {velocity}")
        except ValueError:
            tk.messagebox.showerror("Error", "Invalid velocity value")

    def on_acceleration_entered(self, event):
        try:
            acceleration = int(self.acceleration_entry.get())
            if acceleration < 0:
                tk.messagebox.showerror("Error", "Acceleration must be non-negative")
                return

            self.controller.set_profile_acceleration(acceleration)
            print(f"Profile Acceleration set to: {acceleration}")
        except ValueError:
            tk.messagebox.showerror("Error", "Invalid acceleration value")

    def update_labels(self):
        position = self.controller.get_present_position()
        if position is not None:
            self.current_position_label.config(text=f"Current Position: {position}")
        else:
            self.current_position_label.config(text="Current Position: Error")
        # Schedule the next update
        self.root.after(100, self.update_labels)

    def on_closing(self):
        self.controller.stop()
        self.root.destroy()

    def run(self):
        self.root.mainloop()

def main():
    # Initialize ROS 2 (with error handling for when ROS is not available)
    strain_reader = None
    executor = None
    ros_thread = None
    strain_logging_enabled = ENABLE_STRAIN_LOGGING

    if strain_logging_enabled:
        try:
            rclpy.init()
            strain_reader = OdisiStrainReader()
            executor = MultiThreadedExecutor(num_threads=2)
            executor.add_node(strain_reader)
            ros_thread = threading.Thread(target=executor.spin, daemon=True)
            ros_thread.start()
            print("ROS 2 initialized successfully - strain logging enabled")
        except Exception as e:
            print(f"Warning: Could not initialize ROS 2: {e}")
            print("Continuing without strain data logging...")
            strain_logging_enabled = False

    initialize_csv()
    motor = DynamixelController()
    force_gauge = ForceGaugeReader(FORCE_GAUGE_PORT, FORCE_GAUGE_BAUDRATE)

    print("Integrated Force, Motor, and Strain Data Logger Started")
    print(f"Data will be saved to: {DATA_FILE}")
    print("Press Ctrl+C to stop")

    try:
        for trial_num in range(1):
            print(f"TRIAL NO. {trial_num + 1}")
            initial_position = motor.get_present_position()
            print(f"Initial Position: {initial_position}")
            if initial_position is None:
                print("Error: Could not read initial motor position")
                return

            force_reading = 0
            current_position = initial_position
            motor.set_profile_velocity(VELOCITY_QUICK)
            motor.set_goal_position(STARTING_POSITION)
            time.sleep(5)
            motor.set_profile_velocity(VELOCITY_SLOW)
            motor.set_goal_position(SOFTMAX_POSITION)
            print("Getting initial strain data for zeroing...")
            initial_strain_data = strain_reader.get_raw_strain_data()
            while float(force_gauge.get_force_reading()) <= MAX_FORCE and current_position <= SOFTMAX_POSITION:
                current_position = motor.get_present_position()
                if current_position is None:
                    while current_position is None:
                        print("Error: Could not read current motor position")
                        current_position = motor.get_present_position()
                timestamp = datetime.now().strftime("%S.%f")[:-3]  # Sec.milliseconds
                force_reading = force_gauge.get_force_reading()
                linear_position = (current_position - initial_position)/4096.0
                # Get strain data from ODiSI
                strain_data = None
                if strain_logging_enabled and strain_reader:
                    strain_data = strain_reader.get_zerod_strain_data(initial_strain_data)

                # Create status message
                status_msg = f"[{timestamp}] Force: {force_reading} N | Linear Position: {linear_position:.4f} mm"
                if strain_logging_enabled:
                    if strain_data:
                        strain_info = []
                        for channel, data in strain_data.items():
                            num_points = len(data['strains'])
                            strain_info.append(f"Ch{channel}: {num_points} points")
                        status_msg += f" | Strain: {', '.join(strain_info)}"
                    else:
                        status_msg += " | Strain: No data"

                print(status_msg)
                save_data_to_csv(timestamp, force_reading, linear_position, strain_data)
                time.sleep(LOG_INTERVAL_SECONDS)
            time.sleep(0.1)
            motor.set_profile_velocity(VELOCITY_QUICK)
            time.sleep(0.1)
            motor.set_goal_position(STARTING_POSITION)
            time.sleep(10)

    except KeyboardInterrupt:
        print("\nProcess stopped by user.")
    except Exception as e:
        print(f"Error occurred: {e}")
    finally:
        force_gauge.close()
        del motor
        if executor:
            executor.shutdown()
        if strain_reader:
            strain_reader.destroy_node()
        if strain_logging_enabled:
            rclpy.shutdown()
        print(f"System shutdown complete. Data saved to '{DATA_FILE}'.")

def main_with_gui():
    """Run the GUI version (original functionality)"""
    motor = DynamixelController()
    gui = DynamixelGUI(motor)
    try:
        gui.run()
    except Exception as e:
        print(f"Error in GUI mode: {e}")
    finally:
        motor.stop()


if __name__ == '__main__':
    import sys

    if len(sys.argv) > 1 and sys.argv[1] == '--gui':
        # Run GUI mode
        main_with_gui()
    else:
        # Run integrated data logging mode (default)
        main()
        # force_gauge = ForceGaugeReader(FORCE_GAUGE_PORT, FORCE_GAUGE_BAUDRATE)
        # while True:
        #     print(force_gauge.get_force_reading())
