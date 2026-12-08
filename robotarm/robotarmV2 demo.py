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
    message = f"{round(angle1)},{round(angle2)},{round(angle3)},{round(gripper)}\n"
    arduino.write(message.encode("utf-8"))
    print(f"sending:{message.strip()}")

def ArmGrab(start_b, start_s, start_e, end_b, end_s, end_e):
    time.sleep(2)

    try:
        theta1, theta2, theta3 = ik(start_s, start_e, start_b)
        theta4, theta5, theta6 = ik(end_s, end_e, end_b)

        angle1, angle2, angle3 = ArcToDegree(theta1, theta2, theta3)
        angle4, angle5, angle6 =ArcToDegree(theta4, theta5, theta6)

        SerialSend(90, 90,90, 80)
        time.sleep(2)

        SerialSend(angle1, angle2, angle3, 80)
        time.sleep(3)

        SerialSend(angle1, angle2, angle3, 110)
        time.sleep(1)

        SerialSend(90, 90,90,110)
        time.sleep(3)

        print("grab the object and go back to original")

        SerialSend(angle4, angle5, angle6, 110)
        time.sleep(3)

        SerialSend(angle4, angle5, angle6, 80)
        time.sleep(3)

        SerialSend(90, 90, 90, 90)
        time.sleep(2)
        print("transport complete")
    finally:
        arduino.close()

def main():
    ArmGrab(0, 0, 0, 0, 0,0)


if __name__=="__main__":
    main()

