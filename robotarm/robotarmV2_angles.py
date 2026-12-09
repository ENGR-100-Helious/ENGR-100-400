"""Drive the arm by joint angles (degrees) instead of an XYZ target.

Input order matches robotarmV2.py's theta1, theta2, theta3:
shoulder, elbow, base, followed by the gripper servo angle.
"""

import math
import time

import serial


SERIAL_PORT = "/dev/cu.wchusbserial10"
BAUDRATE = 115200


def JointToServoAngles(theta1_deg, theta2_deg, theta3_deg):
    """Keep the same joint-to-servo mapping as robotarmV2.py."""
    angle1 = 180 - theta1_deg  # shoulder
    angle2 = -theta2_deg       # elbow
    angle3 = 90 + theta3_deg   # base
    return angle1, angle2, angle3


def SerialSend(arduino, angle1, angle2, angle3, gripper_angle):
    message = (
        f"{round(angle1)},{round(angle2)},{round(angle3)},"
        f"{round(gripper_angle)}\n"
    )
    arduino.write(message.encode("utf-8"))
    print(f"sending: {message.strip()}")


def ReadAngle(name, minimum, maximum):
    """Ask for one angle at a time; return None if the user wants to quit."""
    while True:
        raw = input(
            f"type{name}（{minimum:g}～{maximum:g}degree,press q to quit）："
        ).strip()
        if raw.lower() in ("q", "quit", "exit"):
            return None

        try:
            angle = float(raw)
        except ValueError:
            print("type a number and press enter")
            continue

        if not math.isfinite(angle) or not minimum <= angle <= maximum:
            print(f"{name}must betwwen {minimum:g}～{maximum:g} ")
            continue
        return angle


def main():
    print("type shoulder, elbow, base, and gripper angle, type enter when finish")


    try:
        arduino = serial.Serial(
            port=SERIAL_PORT,
            baudrate=BAUDRATE,
            timeout=1,
        )
    except serial.SerialException as exc:
        print(f"Cannot open {SERIAL_PORT}: {exc}")
        return

    try:
        # Opening a Nano's serial port normally resets it.
        time.sleep(2)

        while True:
            theta1 = ReadAngle("shoulder angle", 0, 180)
            if theta1 is None:
                break

            theta2 = ReadAngle("elbow angle", -180, 0)
            if theta2 is None:
                break

            theta3 = ReadAngle("base angle", -90, 90)
            if theta3 is None:
                break

            gripper_angle = ReadAngle("gripper angle", 0, 180)
            if gripper_angle is None:
                break

            joint_angles = (theta1, theta2, theta3)
            servo_angles = JointToServoAngles(*joint_angles)
            all_servo_angles = (*servo_angles, gripper_angle)

            print(f"angle of joints：{joint_angles}")
            print(f"angle for servo：{all_servo_angles}")
            SerialSend(arduino, *all_servo_angles)

    except (KeyboardInterrupt, EOFError):
        print("\nExiting.")
    except serial.SerialException as exc:
        print(f"Serial communication failed: {exc}")
    finally:
        arduino.close()


if __name__ == "__main__":
    main()
