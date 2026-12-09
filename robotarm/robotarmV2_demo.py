import math
import serial

import time

L1 = 78.7
L2 = 125

arduino = serial.Serial(
    port = "/dev/cu.wchusbserial10",
    baudrate = 115200,
    timeout = 1
)

def DistCheck(x, y, z):

    r = math.sqrt(x**2 + y**2)
    d = math.sqrt(r**2 + z**2)
    if abs(L1 - L2) <= d and L1+L2 > d:
        return True
    else:
        return False

def ik(x,y,z):
    r = math.sqrt(x**2 + y**2)
    theta2 = -math.acos((r**2 + z**2 - L1**2 - L2**2)/(2*L1*L2))
    theta1 = math.atan2(z, r) - math.atan2(L2*math.sin(theta2), L1+ L2*math.cos(theta2))
    theta3 = math.atan2(y, x)

    return theta1, theta2, theta3

def ArcToDegree (theta1, theta2, theta3):
    theta1d = math.degrees(theta1)
    theta2d = math.degrees(theta2)
    theta3d = math.degrees(theta3)

    angle1 = 180-theta1d
    angle2 = -theta2d
    angle3 = 90 + theta3d

    return angle1, angle2, angle3


def SerialSend(angle1, angle2, angle3, gripper):
    angles = (angle1, angle2, angle3, gripper)
    if not all(math.isfinite(angle) and 0 <= angle <= 180 for angle in angles):
        raise ValueError(f"servo angle out of range (0-180): {angles}")
    message = f"{round(angle1)},{round(angle2)},{round(angle3)},{round(gripper)}\n"
    arduino.write(message.encode("utf-8"))
    print(f"sending:{message.strip()}")

def ArmGrab(start_x, start_y, start_z, end_x, end_y, end_z):
    time.sleep(2)

    try:
        if not DistCheck(start_x, start_y, start_z):
            raise ValueError("start XYZ is outside the arm's reach")
        if not DistCheck(end_x, end_y, end_z):
            raise ValueError("end XYZ is outside the arm's reach")

        theta1, theta2, theta3 = ik(start_x, start_y, start_z)
        theta4, theta5, theta6 = ik(end_x, end_y, end_z)

        angle1, angle2, angle3 = ArcToDegree(theta1, theta2, theta3)
        angle4, angle5, angle6 =ArcToDegree(theta4, theta5, theta6)

        for label, angles in (
            ("start", (angle1, angle2, angle3)),
            ("end", (angle4, angle5, angle6)),
        ):
            if not all(math.isfinite(angle) and 0 <= angle <= 180 for angle in angles):
                raise ValueError(f"{label} servo angles out of range: {angles}")

        SerialSend(90, 90,90, 85)
        time.sleep(2)

        SerialSend(angle1, angle2, angle3, 80)
        time.sleep(3)

        SerialSend(angle1, angle2, angle3, 125)
        time.sleep(1)

        # Lift at the pickup point without rotating the base yet.
        print("lift the object at the pickup position")
        SerialSend(90, 90, angle3, 125)
        time.sleep(3)

        # Keep the arm raised while the base turns toward the unload point.
        print("rotate the base with the arm raised")
        SerialSend(90, 90, angle6, 125)
        time.sleep(3)

        # Lower the shoulder and elbow only after the base has turned.
        print("lower the arm at the unload position")
        SerialSend(angle4, angle5, angle6, 125)
        time.sleep(3)

        SerialSend(angle4, angle5, angle6, 80)
        time.sleep(3)

        SerialSend(90, 90, 90, 90)
        time.sleep(2)
        print("transport complete")
    finally:
        arduino.close()

def main():
    ArmGrab(106.6, 74.62, -70, 45.25, -131.4, -28.1)


if __name__=="__main__":
    main()

