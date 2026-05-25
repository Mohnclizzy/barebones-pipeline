from dynamixel_sdk import *  # Uses Dynamixel SDK library
import tkinter as tk
from tkinter import font as tkFont
import threading
import time

# Control table addresses
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_OPERATING_MODE = 11
ADDR_PROFILE_VELOCITY = 112
ADDR_PROFILE_ACCELERATION = 108

# Velocity and Acceleration
v_target = 1000
a_target = 100

# Protocol version
PROTOCOL_VERSION = 2.0

# Default settings
DXL_ID = 0
BAUDRATE = 115200
DEVICENAME = '/dev/ttyUSB1'  # ✅ Linux USB device


TORQUE_ENABLE = 1
TORQUE_DISABLE = 0
EXTENDED_POSITION_CONTROL_MODE = 4

# Position limits
MIN_POSITION = -1_000_000
MAX_POSITION = 1_000_000

# Position increment
POSITION_INCREMENT = 1000  # Adjust the increment value as needed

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
    try:
        controller = DynamixelController()
        gui = DynamixelGUI(controller)
        gui.run()
    except Exception as e:
        print(f"Main Error: {e}")

if __name__ == '__main__':
    main()
