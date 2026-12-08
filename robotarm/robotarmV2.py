import math
import serial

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


def SerialSend(angle1, angle2, angle3):
    message = f"{round(angle1)},{round(angle2)},{round(angle3)},140\n"
    arduino.write(message.encode("utf-8"))
    print(f"sending:{message.strip()}")


def main():
    while True:
        try:
            x = float(input("Enter x:"))
            y = float(input("Enter y:"))
            z = float(input("Enter z:"))
        except ValueError:
            print("invalid input")
            return

        if DistCheck(x,y,z) == False:
            print("target can't be reached")
            return
        
        theta1, theta2, theta3 = ik(x,y,z)

        angle1, angle2, angle3 = ArcToDegree(theta1, theta2, theta3)
        print(f"joint angles:{math.degrees(theta1)}, {math.degrees(theta2)}, {math.degrees(theta3)}")
        print(f"servo angles:{angle1}, {angle2}, {angle3}")
        
        if not (0<= angle1 <=180 and 0<=angle2<=180 and 0<=angle3<=180):
            print("servo angle out of range")
            print(f"joint angles:{math.degrees(theta1)}, {math.degrees(theta2)}, {math.degrees(theta3)}")
            print(f"servo angles:{angle1}, {angle2}, {angle3}")
            return

        SerialSend(angle1, angle2, angle3)


if __name__=="__main__":
    main()

