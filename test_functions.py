#!/usr/bin/env python3
"""
Full test script for all DG Communication functions.
Tests all available methods with real device.
"""

from dg_modbus import DGCommunication, DGMotorNum
import time

# Configuration
IP = "192.168.0.72"
PORT = 502
SLAVE_ID = 1


def test_all_functions():
    print("=" * 60)
    print("DG Modbus Full Function Test")
    print("=" * 60)

    # Initialize
    comm = DGCommunication(motor_num=DGMotorNum.DG_3F, dummy=False)
    print(f"Motor num: {comm.motor_num}")

    # Connect
    print("\n[1] Testing connect...")
    result = comm.connect(IP, PORT, SLAVE_ID)
    print(f"    Connect result: {result}")
    if not result:
        print("    ERROR: Failed to connect!")
        return

    try:
        # ==================== System Start (Required for control) ====================
        print("\n[2] Testing system_start (REQUIRED for control)...")
        comm.system_start()
        print("    System started!")

        # ==================== Status Reading ====================
        print("\n" + "=" * 60)
        print("Status Reading Functions")
        print("=" * 60)

        print("\n[3] Testing get_product_id...")
        product_id = comm.get_product_id()
        print(f"    Product ID: {product_id}")

        print("\n[4] Testing get_firmware_version...")
        firmware = comm.get_firmware_version()
        print(f"    Firmware Version: {firmware}")

        print("\n[5] Testing is_moving...")
        moving = comm.is_moving()
        print(f"    Is Moving: {moving}")

        print("\n[6] Testing get_error_code...")
        error = comm.get_error_code()
        print(f"    Error Code: {error}")

        print("\n[7] Testing get_diagnosis_status...")
        diagnosis = comm.get_diagnosis_status()
        print(f"    Diagnosis: {diagnosis}")

        print("\n[8] Testing get_blend_status...")
        blend_status = comm.get_blend_status()
        print(f"    Blend Status: {blend_status}")

        print("\n[9] Testing get_vacuum_status...")
        vacuum = comm.get_vacuum_status()
        print(f"    Vacuum Status: {vacuum}")

        # ==================== Position/Current/Velocity/Temperature ====================
        print("\n" + "=" * 60)
        print("Motor State Functions")
        print("=" * 60)

        print("\n[9] Testing get_position...")
        positions = comm.get_position()
        print(f"    Positions [°]: {positions}")

        print("\n[10] Testing get_current...")
        currents = comm.get_current()
        print(f"    Currents [mA]: {currents}")

        print("\n[11] Testing get_velocity...")
        velocities = comm.get_velocity()
        print(f"    Velocities [rpm]: {velocities}")

        print("\n[12] Testing get_temperature...")
        temps = comm.get_temperature()
        print(f"    Temperatures [°C]: {temps}")

        # ==================== PID Gain Reading ====================
        print("\n" + "=" * 60)
        print("PID Gain Reading Functions")
        print("=" * 60)

        print("\n[13] Testing get_pgain...")
        pgain = comm.get_pgain()
        print(f"    P Gain (x10 scaled): {pgain}")

        print("\n[14] Testing get_dgain...")
        dgain = comm.get_dgain()
        print(f"    D Gain (x10 scaled): {dgain}")

        print("\n[15] Testing get_igain...")
        igain = comm.get_igain()
        print(f"    I Gain (x1000 scaled): {igain}")

        print("\n[16] Testing get_ilimit...")
        ilimit = comm.get_ilimit()
        print(f"    I Limit (x100 scaled): {ilimit}")

        # ==================== Motor Offset & Joint Inpose ====================
        print("\n" + "=" * 60)
        print("Motor Offset & Joint Inpose")
        print("=" * 60)

        print("\n[16-1] Testing get_motor_offset...")
        offset = comm.get_motor_offset()
        print(f"    Motor Offset [°]: {offset}")

        print("\n[16-2] Testing get_joint_inpose...")
        inpose = comm.get_joint_inpose()
        print(f"    Joint Inpose [°]: {inpose}")

        # ==================== Position Control Test ====================
        print("\n" + "=" * 60)
        print("Position Control Test (CAUTION: Will move gripper!)")
        print("=" * 60)

        input("\nPress Enter to test position control (or Ctrl+C to skip)...")

        print("\n[17] Testing set_motion_time...")
        motion_times = [500] * 12  # 500ms for all motors
        comm.set_motion_time(motion_times)
        print(f"    Set motion time [ms]: {motion_times}")

        print("\n[18] Testing set_position (home position)...")
        home_position = [0.0] * 12
        comm.set_position(home_position)
        print(f"    Set position [°]: {home_position}")

        print("    Waiting for motion...")
        time.sleep(1)
        while comm.is_moving():
            time.sleep(0.1)
        print("    Motion complete!")

        print("\n[19] Getting new position...")
        new_positions = comm.get_position()
        print(f"    Current Positions [°]: {new_positions}")

        # ==================== Grasp Control Test ====================
        print("\n" + "=" * 60)
        print("Grasp Control Test")
        print("=" * 60)

        comm.set_position([0.0, 0.0, 40.0, 60.0, 0.0, 0.0, 40.0, 60.0, 0.0, 0.0, 40.0, 60.0])
        print("\n[19] Testing load_pose_recipe...")
        print("    Loaded grasp ready pose")
        time.sleep(0.5)

        input("\nPress Enter to test grasp control (or Ctrl+C to skip)...")

       

        print("\n[20] Testing set_grasp_mode...")
        comm.set_grasp_mode(1)
        print("    Grasp mode set to 1")

        print("\n[21] Testing set_grasp_force...")
        comm.set_grasp_force(50)
        print("    Grasp force set to 50 [N]")

        print("\n[22] Testing start_grasp...")
        comm.start_grasp(True)
        print("    Grasp started")
        time.sleep(2)

        print("\n[23] Testing stop_grasp...")
        comm.start_grasp(False)
        print("    Grasp stopped")

        # ==================== Recipe Control Test ====================
        print("\n" + "=" * 60)
        print("Recipe Control Test")
        print("=" * 60)

        input("\nPress Enter to test recipe control (or Ctrl+C to skip)...")

        print("\n[24] Testing load_pose_recipe...")
        comm.load_pose_recipe(1)
        print("    Loaded pose recipe 1")

        print("\n[25] Testing load_grasp_recipe...")
        comm.load_grasp_recipe(1)
        print("    Loaded grasp recipe 1")

        # ==================== Current Control Mode ====================
        print("\n" + "=" * 60)
        print("Current Control Test (CAUTION: Will move motor 4!)")
        print("=" * 60)
        print("\n    set_current_control_mode(mode)")
        print("        mode: 0 = Position Control, 1 = Current Control")
        print("\n    set_target_current(currents)")
        print("        currents: List of target currents [mA] (can be negative)")

        input("\nPress Enter to test current control (or Ctrl+C to skip)...")

        print("\n[26] Testing current control mode...")
        comm.set_current_control_mode(1)  # Switch to current control
        print("    Switched to current control mode")

        try:
            for i in range(6):  # 6 iterations = 3 seconds
                direction = 100 if i % 2 == 0 else -100
                currents = [0] * 12
                currents[3] = direction  # Motor 4 only

                print(f"\n[26-{i+1}] Motor 4 target current: {direction} mA")
                comm.set_target_current(currents)

                time.sleep(0.5)

                pos = comm.get_position()
                cur = comm.get_current()
                print(f"         Position: {pos[3]:.1f}°, Current: {cur[3]} mA")

        finally:
            # Stop and return to position control
            comm.set_target_current([0] * 12)
            time.sleep(0.1)
            comm.set_current_control_mode(0)
            print("\n    Returned to position control mode")

        # ==================== System Control ====================
        print("\n" + "=" * 60)
        print("System Control (Read Only - Won't modify)")
        print("=" * 60)

        print("\n[26] system_start - Available")
        print("[27] system_stop - Available")
        print("[28] eeprom_write - Available (saves to persistent storage)")
        print("[29] set_ip - Available")
        print("[30] set_subnet_mask - Available")
        print("[31] set_gateway - Available")
        print("[32] set_port - Available")

        print("\n" + "=" * 60)
        print("ALL TESTS COMPLETED SUCCESSFULLY!")
        print("=" * 60)

    except KeyboardInterrupt:
        print("\n\nTest interrupted by user")
    except Exception as e:
        print(f"\n\nERROR: {e}")
        import traceback
        traceback.print_exc()
    finally:
        comm.disconnect()
        print("\nDisconnected")


if __name__ == "__main__":
    test_all_functions()
