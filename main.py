"""
DG Modbus Example

This example demonstrates how to connect to and control a DG Gripper
using the DGCommunication class.

Units:
    Position: degrees (°)
    Current: milliamperes (mA)
    Velocity: rpm
    Temperature: degrees Celsius (°C)
    Motion Time: milliseconds (ms)
    Grasp Force: Newtons (N)
    Motor Offset: degrees (°)
    Joint Inpose: degrees (°)
    P/D Gain: scaled x10
    I Gain: scaled x1000
    I Limit: scaled x100
"""

from dg_modbus import DGCommunication, DGMotorNum


def main():
    # Default connection parameters
    IP = "192.168.0.72"  # Default: 169.254.186.72
    PORT = 502
    SLAVE_ID = 1

    # Create communication instance for DG_3F (12 motors)
    # For DG_4F use DGMotorNum.DG_4F (18 motors)
    # For DG_5F use DGMotorNum.DG_5F (20 motors)
    comm = DGCommunication(motor_num=DGMotorNum.DG_3F, dummy=False)

    # Connect to the gripper
    if not comm.connect(ip=IP, port=PORT, slave_id=SLAVE_ID):
        print(f"Failed to connect to {IP}:{PORT}")
        return

    print(f"Connected to DG Gripper at {IP}:{PORT}")

    try:
        # IMPORTANT: Start system before any motor control
        comm.system_start()
        print("System started")

        # Get device information
        product_id = comm.get_product_id()
        firmware = comm.get_firmware_version()
        print(f"Product ID: {product_id}, Firmware: {firmware}")

        # Get current positions [°]
        positions = comm.get_position()
        print(f"Current positions [°]: {positions}")

        # Get current motor currents [mA]
        currents = comm.get_current()
        print(f"Motor currents [mA]: {currents}")

        # Get motor velocities [rpm]
        velocities = comm.get_velocity()
        print(f"Motor velocities [rpm]: {velocities}")

        # Get motor temperatures [°C]
        temperatures = comm.get_temperature()
        print(f"Motor temperatures [°C]: {temperatures}")

        # Get PID gains (scaled values)
        pgain = comm.get_pgain()
        dgain = comm.get_dgain()
        igain = comm.get_igain()
        ilimit = comm.get_ilimit()
        print(f"P Gain (x10): {pgain}")
        print(f"D Gain (x10): {dgain}")
        print(f"I Gain (x1000): {igain}")
        print(f"I Limit (x100): {ilimit}")

        # Get motor offset and joint inpose [°]
        offset = comm.get_motor_offset()
        inpose = comm.get_joint_inpose()
        print(f"Motor Offset [°]: {offset}")
        print(f"Joint Inpose [°]: {inpose}")

        # Get diagnosis status
        diagnosis = comm.get_diagnosis_status()
        print(f"Diagnosis: {diagnosis}")

    finally:
        # Disconnect
        comm.disconnect()
        print("Disconnected")


if __name__ == "__main__":
    main()
