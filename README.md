# DG Modbus

DG Gripper Modbus TCP Communication Library for TESOLLO DG series grippers.

## Supported Devices

- **DG-3F**: 12 motors (3 fingers)
- **DG-4F**: 18 motors (4 fingers)
- **DG-5F**: 20 motors (5 fingers)

## Installation

```bash
uv sync
```

## Quick Start

```python
from dg_modbus import DGCommunication, DG_Motor_num

# Create communication instance
comm = DGCommunication(motor_num=DG_Motor_num.DG_3F)

# Connect to gripper (default IP: 169.254.186.72, port: 502)
comm.connect(ip="169.254.186.72", port=502, slave_id=1)

# Get current position
positions = comm.get_position()
print(f"Current positions: {positions}")

# Set target position
target = [0.0] * 12  # Home position for DG-3F
comm.set_position(target)

# Disconnect
comm.disconnect()
```

## Default Network Configuration

| Parameter | Default Value |
|-----------|---------------|
| IP | 169.254.186.72 |
| Port | 502 |
| Subnet Mask | 255.255.255.0 |
| Gateway | 192.168.1.1 |

## Features

### Position Control
- `get_position()`: Get current motor positions
- `set_position(positions)`: Set target positions
- `set_motion_time(times)`: Set motion time for each motor

### Grasp Control
- `start_grasp(start)`: Start/stop grasping
- `set_grasp_mode(mode)`: Set grasp mode
- `set_grasp_force(force)`: Set grasp force
- `load_grasp_recipe(index)`: Load grasp recipe

### PID Gain Control
- `get_pgain()` / `set_pgain(gains)`: P gain
- `get_dgain()` / `set_dgain(gains)`: D gain
- `get_igain()` / `set_igain(gains)`: I gain
- `get_ilimit()` / `set_ilimit(limits)`: I limit

### Status Reading
- `is_moving()`: Check if moving
- `get_current()`: Get motor currents
- `get_velocity()`: Get motor velocities
- `get_temperature()`: Get motor temperatures
- `get_error_code()`: Get error code
- `get_diagnosis_status()`: Get diagnosis information

### Recipe Management
- `load_pose_recipe(index)`: Load pose recipe
- `save_current_pose_recipe(index)`: Save current pose
- `start_blend_recipe(start)`: Start blend recipe

### Network Configuration
- `set_ip(ip)`: Set IP address
- `set_subnet_mask(mask)`: Set subnet mask
- `set_gateway(gateway)`: Set gateway
- `eeprom_write()`: Save to EEPROM (persistent)

> **Note**: Network configuration changes take effect after power cycle.

## Example: Change IP Address

```python
from dg_modbus import DGCommunication

comm = DGCommunication()
comm.connect("169.254.186.72", 502)

comm.set_ip("169.254.186.73")
comm.set_subnet_mask("255.255.255.0")
comm.set_gateway("192.168.1.1")
comm.eeprom_write()  # Save to persistent storage

comm.disconnect()
# Restart gripper power to apply changes
```

## Running Examples

```bash
uv run python main.py
```

## License

BSD-3-Clause License - Copyright 2025 TESOLLO
# dg_modbus
