import math
import json
import socket
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

ARM_IP = "192.168.50.213"
ARM_PORT = 5006

L1 = 78.7
L2 = 125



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



class RobotArmNode(Node):
    def __init__(self):
        super().__init__("robotarm_node")
        self.state = "IDLE"

        self.mission_sub = self.create_subscription(
            String,
            "/mission",
            self.mission_callback,
            10
        )

        self.mission_pub = self.create_publisher(
            String,
            "/mission",
            10
        )

        self.arm_sock = self.connect_arm()

    def connect_arm(self):
        sock = socket.create_connection(
            (ARM_IP, ARM_PORT),
            timeout = 3
        )

        sock.setsockopt (
            socket.IPPROTO_TCP,
            socket.TCP_NODELAY,
            1
        )


        self.get_logger().info(
            f"Connected to Arm ESP32:{ARM_IP}:{ARM_PORT}"
        )
        return sock

    def mission_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError as e:
            self.get_logger().warning(
                f"Invalid mission messgae:{e}"
            )
            return

        if not isinstance(data, dict):
            return
        action = data.get("action")

        if self.state == "IDLE":
            if(action == "start"):
                self.transition_to("LOADING")
                try:
                    success = self.ArmGrab(106.6, 74.62, -70, 45.25, -131.4, -28.1)
                except (OSError, ValueError) as e:
                    self.get_logger().error(str(e))
                    success = False
                    
                if success:
                    self.transition_to("READY_TO_GO")
                    self.publish_status(action = "loading complete")
                else:
                    self.transition_to("ERROR")
                    self.publish_status(action = "loading failed")

        elif self.state == "READY_TO_GO":
            if (action == "start line following"):
                self.transition_to("WAITING_UNLOAD_COMMAND")
        

        elif self.state == "WAITING_UNLOAD_COMMAND":
            if(action == "at shelf"):
                self.transition_to("UNLOADING")
                try:
                    success = self.ArmGrab(45.25, -131.4, -28.1, 106.6, 74.62, -70)
                except (OSError, ValueError) as e:
                    self.get_logger().error(str(e))
                    success = False

                if success:
                    self.transition_to("MISSION_COMPLETE")
                    self.publish_status(action = "finish unload")
                else:
                    self.transition_to("ERROR")
                    self.publish_status(action = "unloading failed")


    def publish_status(self, action, detail = ""):
        data = {
            "state": self.state,
            "action": action,
            "detail": detail
        }

        msg = String()
        msg.data = json.dumps(data)

        self.mission_pub.publish(msg)

    def transition_to(self, new_state):
        if new_state == self.state:
            return

        old_state = self.state
        self.state = new_state

        self.get_logger().info(
            f"State transition:{old_state} -> {new_state}"
        )

        self.publish_status(
            action = "state_changed",
            detail = f"{old_state} -> {new_state}"
        )


    def send_angles(self, angle1, angle2, angle3, gripper):
        """Send shoulder, elbow, base, gripper angles to the tag/arm ESP32."""
        angles = [
            round(angle1),
            round(angle2),
            round(angle3),
            round(gripper)
        ]
        if any(angle < 0 or angle > 180 for angle in angles):
            raise ValueError(f"Arm angle outside 0..180: {angles}")
        message = f"{angles[0]}, {angles[1]}, {angles[2]}, {angles[3]}\n"
        self.arm_sock.sendall(message.encode("utf-8"))

        self.get_logger().info(f"Sent arm angles: {message.strip()}")

    def ArmGrab(self, start_x, start_y, start_z, end_x, end_y, end_z):

        if not DistCheck(start_x, start_y, start_z):
            self.get_logger().warning(
                "start position unreachable"
            )
            return False

        if not DistCheck(end_x, end_y, end_z):
            self.get_logger().warning(
                "end position unreachable"
            )
            return False
        time.sleep(2)

        theta1, theta2, theta3 = ik(start_x, start_y, start_z)
        theta4, theta5, theta6 = ik(end_x, end_y, end_z)

        angle1, angle2, angle3 = ArcToDegree(theta1, theta2, theta3)
        angle4, angle5, angle6 =ArcToDegree(theta4, theta5, theta6)

        self.send_angles(90, 90,90, 80)
        time.sleep(2)

        self.send_angles(angle1, angle2, angle3, 80)
        time.sleep(3)

        self.send_angles(angle1, angle2, angle3, 110)
        time.sleep(1)

        self.send_angles(90, 90,90,110)
        time.sleep(3)

        print("grab the object and go back to original")

        self.send_angles(angle4, angle5, angle6, 110)
        time.sleep(3)

        self.send_angles(angle4, angle5, angle6, 80)
        time.sleep(3)

        self.send_angles(90, 90, 90, 90)
        time.sleep(2)
        print("transport complete")
        return True

def main():
    rclpy.init()
    node = None

    try:
        node = RobotArmNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except OSError as e:
        print(f"Communication error: {e}")

    finally:
        if node is not None:
            node.arm_sock.close()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
