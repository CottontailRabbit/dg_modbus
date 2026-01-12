# Copyright 2025 TESOLLO
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the TESOLLO nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
DG Gripper Communication Module

This module provides communication functionality for DG (Delto Gripper) devices
using Modbus TCP protocol.

Default values:
    IP: 169.254.186.72
    PORT: 502
    SUBNET_MASK: 255.255.255.0
    DEFAULT_GATEWAY: 192.168.1.1
"""

from pymodbus.client import ModbusTcpClient
import threading
import struct
from typing import Optional

from .dg_enum import DGMotorNum, DGHoldingRegisters, DGInputRegisters


class DGCommunication:
    """
    Communication class for DG Gripper control via Modbus TCP.
    
    Sends commands and receives data from DG Gripper devices.
    """

    def __init__(self, motor_num: DGMotorNum = DGMotorNum.DG_3F, dummy: bool = False):
        """
        Initialize DG Communication.
        
        Args:
            motor_num: Number of motors (DG_3F=12, DG_4F=18, DG_5F=20)
            dummy: If True, simulates communication without actual device
        """
        self.client: Optional[ModbusTcpClient] = None
        self.slave_id: int = 1
        self.dummy: bool = dummy
        self.motor_num: int = motor_num.value
        self.lock = threading.Lock()

    def __del__(self):
        self.disconnect()

    def connect(self, ip: str, port: int = 502, slave_id: int = 1) -> bool:
        """
        Connect to DG Gripper.
        
        Args:
            ip: IP address of the gripper
            port: Modbus TCP port (default: 502)
            slave_id: Modbus slave ID (default: 1)
            
        Returns:
            True if connection successful, False otherwise
        """
        self.slave_id = slave_id
        
        if self.dummy:
            print(f"[DUMMY] Connecting to {ip}:{port}")
            return True

        self.client = ModbusTcpClient(host=ip, port=port)
        return self.client.connect()

    def disconnect(self):
        """Disconnect from DG Gripper."""
        if self.dummy:
            print("[DUMMY] Disconnecting")
            return

        if self.client is not None:
            self.client.close()

    def write_registers(self, address: int, values: list[int]):
        """
        Write multiple registers.
        
        Args:
            address: Starting register address
            values: List of values to write
        """
        if self.dummy:
            print(f"[DUMMY] Writing registers at {address}: {values}")
            return

        with self.lock:
            self.client.write_registers(
                address=address, values=values, device_id=self.slave_id
            )

    def write_register(self, address: int, value: int):
        """
        Write a single register.
        
        Args:
            address: Register address
            value: Value to write
        """
        if self.dummy:
            print(f"[DUMMY] Writing register at {address}: {value}")
            return

        with self.lock:
            self.client.write_register(
                address=address, value=value, device_id=self.slave_id
            )

    # ==================== System Control ====================

    def system_stop(self):
        """Stop the system."""
        self.write_register(DGHoldingRegisters.SYSTEM_STOP_START, 0)

    def system_start(self):
        """Start the system."""
        self.write_register(DGHoldingRegisters.SYSTEM_STOP_START, 1)

    def eeprom_write(self):
        """Write current settings to EEPROM (persistent storage)."""
        self.write_register(DGHoldingRegisters.EEPROM_WRITE, 1)

    # ==================== Position Control ====================

    def get_position(self) -> list[float]:
        """
        Get current position of all motors.
        
        Returns:
            List of motor positions in degrees (0.1° resolution)
        """
        if self.dummy:
            print("[DUMMY] Getting position")
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.MOTOR1_CURRENT_POSITION,
                count=self.motor_num,
                device_id=self.slave_id
            )

        status = list(result.registers)
        for i in range(self.motor_num):
            # Convert unsigned 16-bit to signed 16-bit, then scale
            status[i] = (status[i] if status[i] < 32768 else status[i] - 65536) / 10.0

        return status

    def set_position(self, position: list[float]):
        """
        Set target position for all motors.
        
        Args:
            position: List of target positions in degrees (0.1° resolution)
        """
        if self.dummy:
            print(f"[DUMMY] Setting position: {position}")
            return

        if len(position) != self.motor_num:
            raise ValueError(f"Position list must have {self.motor_num} elements")

        # Convert float positions to unsigned 16-bit integers
        int_position = [
            struct.unpack('H', struct.pack('h', int(x * 10)))[0]
            for x in position
        ]

        with self.lock:
            self.client.write_registers(
                address=DGHoldingRegisters.MOTOR1_TARGET_POSITION,
                values=int_position,
                device_id=self.slave_id
            )

    # ==================== Motion Time Control ====================

    def set_motion_time(self, motion_time: list[int]):
        """
        Set motion time for all motors.
        
        Args:
            motion_time: List of motion times in ms (milliseconds)
        """
        if len(motion_time) != self.motor_num:
            raise ValueError(f"Motion time list must have {self.motor_num} elements")

        self.write_registers(
            DGHoldingRegisters.MOTOR1_MOTION_TIME,
            motion_time
        )

    def set_finger_motion_time(self, finger_times: list[int]):
        """
        Set motion time for each finger (1-5).
        
        Args:
            finger_times: List of 5 motion times for fingers
        """
        if len(finger_times) != 5:
            raise ValueError("Finger times list must have 5 elements")

        self.write_registers(
            DGHoldingRegisters.FINGER1_MOTION_TIME,
            finger_times
        )

    # ==================== Current Reading ====================

    def get_current(self) -> list[int]:
        """
        Get current consumption of all motors.
        
        Returns:
            List of motor currents in mA (milliamperes)
        """
        if self.dummy:
            return [0] * self.motor_num

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.MOTOR1_CURRENT_CURRENT,
                count=self.motor_num,
                device_id=self.slave_id
            )

        return list(result.registers)

    def get_velocity(self) -> list[int]:
        """
        Get current velocity of all motors.
        
        Returns:
            List of motor velocities in rpm
        """
        if self.dummy:
            return [0] * self.motor_num

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.MOTOR1_CURRENT_VELOCITY,
                count=self.motor_num,
                device_id=self.slave_id
            )

        return list(result.registers)

    def get_temperature(self) -> list[float]:
        """
        Get temperature of all motors.
        
        Returns:
            List of motor temperatures in °C (0.1°C resolution)
        """
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.MOTOR1_CURRENT_TEMPERATURE,
                count=self.motor_num,
                device_id=self.slave_id
            )

        return [t / 10.0 for t in result.registers]

    # ==================== PID Gain Control ====================

    def get_pgain(self) -> list[float]:
        """Get P gain for all motors (scaled, actual value = register/10)."""
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_holding_registers(
                address=DGHoldingRegisters.MOTOR1_PGAIN,
                count=self.motor_num,
                device_id=self.slave_id
            )
        return [v / 10.0 for v in result.registers]

    def set_pgain(self, pgain: list[float]):
        """Set P gain for all motors (scaled, register = value*10)."""
        if len(pgain) != self.motor_num:
            raise ValueError(f"P gain list must have {self.motor_num} elements")

        self.write_registers(DGHoldingRegisters.MOTOR1_PGAIN, [int(v * 10) for v in pgain])

    def get_dgain(self) -> list[float]:
        """Get D gain for all motors (scaled, actual value = register/10)."""
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_holding_registers(
                address=DGHoldingRegisters.MOTOR1_DGAIN,
                count=self.motor_num,
                device_id=self.slave_id
            )
        return [v / 10.0 for v in result.registers]

    def set_dgain(self, dgain: list[float]):
        """Set D gain for all motors (scaled, register = value*10)."""
        if len(dgain) != self.motor_num:
            raise ValueError(f"D gain list must have {self.motor_num} elements")

        self.write_registers(DGHoldingRegisters.MOTOR1_DGAIN, [int(v * 10) for v in dgain])

    def get_igain(self) -> list[float]:
        """Get I gain for all motors (scaled, actual value = register/1000)."""
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_holding_registers(
                address=DGHoldingRegisters.MOTOR1_IGAIN,
                count=self.motor_num,
                device_id=self.slave_id
            )
        return [v / 1000.0 for v in result.registers]

    def set_igain(self, igain: list[float]):
        """Set I gain for all motors (scaled, register = value*1000)."""
        if len(igain) != self.motor_num:
            raise ValueError(f"I gain list must have {self.motor_num} elements")

        self.write_registers(DGHoldingRegisters.MOTOR1_IGAIN, [int(v * 1000) for v in igain])

    def get_ilimit(self) -> list[float]:
        """Get I limit for all motors (scaled, actual value = register/100)."""
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_holding_registers(
                address=DGHoldingRegisters.MOTOR1_ILIMIT,
                count=self.motor_num,
                device_id=self.slave_id
            )
        return [v / 100.0 for v in result.registers]

    def set_ilimit(self, ilimit: list[float]):
        """Set I limit for all motors (scaled, register = value*100)."""
        if len(ilimit) != self.motor_num:
            raise ValueError(f"I limit list must have {self.motor_num} elements")

        self.write_registers(DGHoldingRegisters.MOTOR1_ILIMIT, [int(v * 100) for v in ilimit])

    # ==================== Grasp Control ====================

    def start_grasp(self, start: bool = True):
        """Start or stop grasping."""
        self.write_register(DGHoldingRegisters.START_GRASP, 1 if start else 0)

    def load_grasp_recipe(self, recipe_index: int):
        """Load a grasp recipe from memory."""
        self.write_register(DGHoldingRegisters.LOAD_GRASP_RECIPE, recipe_index)

    def save_grasp_recipe(self, recipe_index: int):
        """Save current grasp settings to a recipe slot."""
        self.write_register(DGHoldingRegisters.SAVE_GRASP_RECIPE, recipe_index)

    def set_grasp_mode(self, mode: int):
        """Set grasp mode."""
        self.write_register(DGHoldingRegisters.SET_GRASP_MODE, mode)

    def set_grasp_force(self, force: int):
        """Set grasp force in N (Newtons)."""
        self.write_register(DGHoldingRegisters.SET_GRASP_FORCE, force)

    def set_grasp_option(self, option: int):
        """Set grasp option."""
        self.write_register(DGHoldingRegisters.SET_GRASP_OPTION, option)

    def set_grasp_smooth(self, smooth: int):
        """Set smooth grasping option."""
        self.write_register(DGHoldingRegisters.SET_GRASP_SMOOTH_GRASPING, smooth)

    # ==================== Pose Recipe Control ====================

    def load_pose_recipe(self, recipe_index: int):
        """Load a pose recipe from memory."""
        self.write_register(DGHoldingRegisters.LOAD_POSE_RECIPE, recipe_index)

    def save_current_pose_recipe(self, recipe_index: int):
        """Save current pose to a recipe slot."""
        self.write_register(DGHoldingRegisters.SAVE_CURRENT_POSE_RECIPE, recipe_index)

    def save_target_pose_recipe(self, recipe_index: int):
        """Save target pose to a recipe slot."""
        self.write_register(DGHoldingRegisters.SAVE_TARGET_POSE_RECIPE, recipe_index)

    def set_teach_mode(self, mode: int):
        """Set motion teach mode."""
        self.write_register(DGHoldingRegisters.MOTION_TEACH_MODE, mode)

    # ==================== Blend Recipe Control ====================

    def start_blend_recipe(self, start: bool = True):
        """Start or stop blend recipe execution."""
        self.write_register(DGHoldingRegisters.START_BLEND_RECIPE, 1 if start else 0)

    def save_blend_recipe(self, recipe_index: int):
        """Save blend recipe."""
        self.write_register(DGHoldingRegisters.SAVE_BLEND_RECIPE, recipe_index)

    def add_blend_recipe(self, value: int):
        """Add to blend recipe."""
        self.write_register(DGHoldingRegisters.ADD_BLEND_RECIPE, value)

    def set_blend_pose_recipe(self, recipe_index: int):
        """Set blend pose recipe."""
        self.write_register(DGHoldingRegisters.SET_BLEND_POSE_RECIPE, recipe_index)

    def set_blend_gain_recipe(self, recipe_index: int):
        """Set blend gain recipe."""
        self.write_register(DGHoldingRegisters.SET_BLEND_GAIN_RECIPE, recipe_index)

    def set_blend_wait_time(self, wait_time: int):
        """Set blend wait time in milliseconds."""
        self.write_register(DGHoldingRegisters.SET_BLEND_WAIT_TIME, wait_time)

    # ==================== Network Configuration ====================

    def set_ip(self, ip: str):
        """
        Set IP address of the gripper.
        
        Note: Changes take effect after power cycle.
        
        Args:
            ip: IP address in format "xxx.xxx.xxx.xxx"
        """
        ip_parts = ip.split('.')
        if len(ip_parts) != 4:
            raise ValueError("Invalid IP address format")

        ip_values = list(map(int, ip_parts))
        self.write_registers(DGHoldingRegisters.ETHERNET_IP_1, ip_values)

    def set_subnet_mask(self, subnet_mask: str):
        """
        Set subnet mask of the gripper.
        
        Note: Changes take effect after power cycle.
        
        Args:
            subnet_mask: Subnet mask in format "xxx.xxx.xxx.xxx"
        """
        mask_parts = subnet_mask.split('.')
        if len(mask_parts) != 4:
            raise ValueError("Invalid subnet mask format")

        mask_values = list(map(int, mask_parts))
        self.write_registers(DGHoldingRegisters.ETHERNET_SUBNET_1, mask_values)

    def set_gateway(self, gateway: str):
        """
        Set gateway address of the gripper.
        
        Note: Changes take effect after power cycle.
        
        Args:
            gateway: Gateway address in format "xxx.xxx.xxx.xxx"
        """
        gw_parts = gateway.split('.')
        if len(gw_parts) != 4:
            raise ValueError("Invalid gateway format")

        gw_values = list(map(int, gw_parts))
        self.write_registers(DGHoldingRegisters.ETHERNET_GATEWAY_1, gw_values)

    def set_port(self, port: int):
        """Set Modbus TCP port."""
        self.write_register(DGHoldingRegisters.ETHERNET_PORT, port)

    def set_modbus_slave_id(self, slave_id: int):
        """Set Modbus slave ID."""
        self.write_register(DGHoldingRegisters.MODBUS_SLAVE_ID, slave_id)

    def set_rs485_baudrate(self, baudrate: int):
        """Set RS485 baudrate."""
        self.write_register(DGHoldingRegisters.RS485_BAUDRATE, baudrate)

    # ==================== Motor Offset Control ====================

    def get_motor_offset(self) -> list[float]:
        """Get motor offset values for all motors in degrees (0.1° resolution, can be negative)."""
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_holding_registers(
                address=DGHoldingRegisters.MOTOR1_OFFSET,
                count=self.motor_num,
                device_id=self.slave_id
            )
        # Convert unsigned to signed, then scale
        return [(v if v < 32768 else v - 65536) / 10.0 for v in result.registers]

    def set_motor_offset(self, offsets: list[float]):
        """Set motor offset values in degrees (0.1° resolution, can be negative)."""
        if len(offsets) != self.motor_num:
            raise ValueError(f"Offset list must have {self.motor_num} elements")

        # Convert to signed int, then to unsigned 16-bit
        unsigned_offsets = [
            struct.unpack('H', struct.pack('h', int(v * 10)))[0] for v in offsets
        ]
        self.write_registers(DGHoldingRegisters.MOTOR1_OFFSET, unsigned_offsets)

    # ==================== Joint Inpose Control ====================

    def get_joint_inpose(self) -> list[float]:
        """Get joint inpose values for all motors in degrees (0.1° resolution)."""
        if self.dummy:
            return [0.0] * self.motor_num

        with self.lock:
            result = self.client.read_holding_registers(
                address=DGHoldingRegisters.MOTOR1_JOINT_INPOSE,
                count=self.motor_num,
                device_id=self.slave_id
            )
        return [v / 10.0 for v in result.registers]

    def set_joint_inpose(self, inpose: list[float]):
        """Set joint inpose values for all motors in degrees (0.1° resolution)."""
        if len(inpose) != self.motor_num:
            raise ValueError(f"Inpose list must have {self.motor_num} elements")

        self.write_registers(DGHoldingRegisters.MOTOR1_JOINT_INPOSE, [int(v * 10) for v in inpose])

    # ==================== Status Reading ====================

    def is_moving(self) -> bool:
        """Check if the gripper is currently moving."""
        if self.dummy:
            return False

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.IS_MOVING,
                count=1,
                device_id=self.slave_id
            )
        return result.registers[0] != 0

    def get_blend_status(self) -> int:
        """Get blend recipe execution status."""
        if self.dummy:
            return 0

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.BLEND_STATUS,
                count=1,
                device_id=self.slave_id
            )
        return result.registers[0]

    def get_product_id(self) -> int:
        """Get product ID."""
        if self.dummy:
            return 0

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.PRODUCT_ID,
                count=1,
                device_id=self.slave_id
            )
        return result.registers[0]

    def get_firmware_version(self) -> int:
        """Get firmware version."""
        if self.dummy:
            return 0

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.FIRMWARE_VERSION,
                count=1,
                device_id=self.slave_id
            )
        return result.registers[0]

    def get_error_code(self) -> int:
        """Get current error code."""
        if self.dummy:
            return 0

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.ERROR_CODE,
                count=1,
                device_id=self.slave_id
            )
        return result.registers[0]

    def get_diagnosis_status(self) -> dict:
        """
        Get diagnosis status for motors.
        
        Returns:
            Dictionary with diagnosis information
        """
        if self.dummy:
            return {
                "motor_connection": 0,
                "current": 0,
                "joint": 0,
                "temperature": 0,
                "oscillation": 0,
            }

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.DIAGNOSIS_MOTOR_CONNECTION_STATUS,
                count=6,
                device_id=self.slave_id
            )

        return {
            "motor_connection": result.registers[0],
            "current": result.registers[1],
            "joint": result.registers[2],
            "temperature": result.registers[3],
            "oscillation": result.registers[5],
        }

    # ==================== Current Control Mode ====================

    def set_current_control_mode(self, mode: int):
        """
        Set current control mode.
        
        Args:
            mode: 0 = position control, 1 = current control
        """
        self.write_register(DGHoldingRegisters.CURRENT_CONTROL_MODE, mode)

    def set_target_current(self, currents: list[int]):
        """
        Set target current for all motors.
        
        Args:
            currents: List of target currents in mA (milliamperes, can be negative)
        """
        if len(currents) != self.motor_num:
            raise ValueError(f"Current list must have {self.motor_num} elements")

        # Convert signed to unsigned 16-bit
        unsigned_currents = [
            struct.unpack('H', struct.pack('h', c))[0] for c in currents
        ]
        self.write_registers(DGHoldingRegisters.MOTOR1_TARGET_CURRENT, unsigned_currents)

    # ==================== Vacuum Control ====================

    def set_finger_vacuum(self, finger_index: int, value: int):
        """
        Set vacuum value for a finger (1-3).
        
        Args:
            finger_index: Finger number (1-3)
            value: Vacuum value
        """
        if finger_index < 1 or finger_index > 3:
            raise ValueError("Finger index must be 1, 2, or 3")

        address = DGHoldingRegisters.FINGER1_VACUUM + (finger_index - 1)
        self.write_register(address, value)

    def get_vacuum_status(self) -> int:
        """Get vacuum status."""
        if self.dummy:
            return 0

        with self.lock:
            result = self.client.read_input_registers(
                address=DGInputRegisters.VACUM_STATUS,
                count=1,
                device_id=self.slave_id
            )
        return result.registers[0]

    # ==================== Initial Settings ====================

    def set_initial_pose_recipe(self, recipe_index: int):
        """Set initial pose recipe to load on startup."""
        self.write_register(DGHoldingRegisters.INITIAL_POSE_RECIPE, recipe_index)

    def set_initial_gain_recipe(self, recipe_index: int):
        """Set initial gain recipe to load on startup."""
        self.write_register(DGHoldingRegisters.INITIAL_GAIN_RECIPE, recipe_index)

    def set_initial_grasp_recipe(self, recipe_index: int):
        """Set initial grasp recipe to load on startup."""
        self.write_register(DGHoldingRegisters.INITIAL_GRASP_RECIPE, recipe_index)

    def set_low_pass_filter_alpha(self, alpha: int):
        """Set low pass filter alpha value."""
        self.write_register(DGHoldingRegisters.LOW_PASS_FILTER_ALPHA, alpha)
