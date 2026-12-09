from pupil_apriltags import Detector
from .project_functions import (
    detect_line_in_region,
    draw_fitted_line,
    get_direction,
    obstacle_message,
    open_video,
    send_command,
    socket_setup,
)
import cv2
import socket
import numpy as np
import time

import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

APRIL_TAG_IP = "192.168.50.213"
LINE_FOLLOW_IP = "192.168.50.214"
TCP_PORT = 5005
april_tag_url = f"http://{APRIL_TAG_IP}/stream"
line_follow_url = f"http://{LINE_FOLLOW_IP}/stream"

CONNECT_TIMEOUT = 3
SEND_TIMEOUT = 2
RECONNECT_DELAY = 1
MAX_VIDEO_FAILURES = 5

isAtFork = False
isAtShelf = False
angle_weight = 10

# ----------------------------------------------------------------------
# Tunables
# ----------------------------------------------------------------------
LOW_ORANGE = np.array([21, 16, 63], dtype=np.uint8)    # V=15 matches your older version
HIGH_ORANGE = np.array([70,180,255], dtype=np.uint8)

ANGLE_WEIGHT = 10            # weight of the line-slope term in the steering error

FORK_CONFIRM_FRAMES = 2      # consecutive frames needed to confirm a fork
FORK_WIDTH_FRAC = 0.95       # contour must span this fraction of the width
FORK_MIN_AREA_FRAC = 0.005   # ignore contours smaller than this fraction of the frame

CENTER_TOLERANCE = 0.1       # |middle error| below this counts as centered (tune to your units)
CENTER_CONFIRM_FRAMES = 3    # consecutive centered frames needed to finish a turn
TURN_TIMEOUT = 10.0          # seconds before turn_to_branch gives up
TAG_WAIT_TIMEOUT = 5.0       # stay stopped if no known shelf tag is found



class MotionControllNode(Node):
    def __init__(self):
        super().__init__("motioncontrol_node")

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


        self.detector = Detector(
        families="tag36h11",
        nthreads=1,
        quad_decimate=1.0,
        quad_sigma=0.0,
        refine_edges=1,
        decode_sharpening=0.25,
        debug=0)

        time.sleep(2)
        # Only the navigation ESP32 accepts drive commands. The tag/arm ESP32
        # provides its camera stream over HTTP and arm commands on port 5006.
        self.sockLF = socket_setup(LINE_FOLLOW_IP)

        self.line_follow_camera = Camera(line_follow_url)
        self.april_tag_camera = Camera(april_tag_url)

        self.state = "IDLE"



    def mission_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError as e:
            self.get_logger().warning(
                f"Invalid mission message:{e}"
            )
            return

        if not isinstance(data, dict):
            return
        action = data.get("action")

        if action in ("loading failed", "unloading failed"):
            self.transition_to("ERROR")
            return

        elif self.state == "IDLE":
            if action == "loading complete":
                self.transition_to("GOING")
                self.publish_status(action = "start line following")

                try:
                    success = self.navigate_to_shelf()


                except Exception as e:
                    self.get_logger().error(str(e))
                    success = False

                finally:
                    try:
                        self.sockLF = send_command(self.sockLF, "999\n")
                    except OSError as e:
                        self.get_logger().error(str(e))
                        success = False


                if success:
                    self.transition_to("READY_TO_UNLOAD")
                    self.publish_status(action = "at shelf")

                else:
                    self.transition_to("ERROR")
                    self.publish_status(action = "navigation failed")
                    
        elif self.state == "READY_TO_UNLOAD":
            if action == "finish unload":
                self.transition_to("MISSION_COMPLETE")
    def cleanup(self):
        try:
            self.sockLF = send_command(self.sockLF, "999\n")
        finally:
            self.sockLF.close()
            self.line_follow_camera.release()
            self.april_tag_camera.release()
            cv2.destroyAllWindows()



    def navigate_to_shelf(self):
        self.sockLF, result = follow_line(self.sockLF, self.line_follow_camera, True)
        if result != "fork":
            return False

        direction = "none"
        deadline = time.monotonic() + TAG_WAIT_TIMEOUT
        while time.monotonic() < deadline:
            _, frame = self.april_tag_camera.read()
            if frame is None:
                continue

            direction = get_direction(self.detector, frame)
            print(direction)
        
            if direction != "none":
                break

        if direction == "none":
            self.get_logger().error("No known AprilTag direction found at the fork")
            return False

        # This turn reaches the shelf aisle; the tag selects the final branch.
        self.sockLF, result = turn_to_branch(self.sockLF, .75, "right")

        if result != "centered":
            return False
        
        self.sockLF, result = follow_line(self.sockLF, self.line_follow_camera, False)

        if result != "shelf":
            return False
        
        self.sockLF, result = turn_to_branch(self.sockLF, 1, direction)  # pick your branch

        return result == "centered"
        
    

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

# ----------------------------------------------------------------------
# Camera wrapper (keeps the stream open across both functions)
# ----------------------------------------------------------------------
class Camera:
    def __init__(self, url):
        self.url = url
        self.vid = None
        self.failures = 0

    def read(self, sock=None):
        """Return (control socket, frame); a camera without motors passes no socket."""
        if self.vid is None:
            self.vid = open_video(self.url)
            if self.vid is None:
                print("Camera stream unavailable.")
                if sock is not None:
                    sock = send_command(sock, "STOP\n")
                time.sleep(RECONNECT_DELAY)
                return sock, None

        ret, frame = self.vid.read()

        if not ret or frame is None:
            self.failures += 1
            print(f"Failed to read camera frame ({self.failures}/{MAX_VIDEO_FAILURES}).")

            # Stop rather than following an old camera frame.
            if sock is not None:
                sock = send_command(sock, "STOP\n")

            if self.failures >= MAX_VIDEO_FAILURES:
                self.release()
            time.sleep(0.1)
            return sock, None

        self.failures = 0
        return sock, frame

    def flush(self, n=5):
        """Discard buffered frames so we don't steer on stale images after a pause."""
        if self.vid is not None:
            for _ in range(n):
                self.vid.grab()

    def release(self):
        if self.vid is not None:
            self.vid.release()
        self.vid = None
        self.failures = 0


# ----------------------------------------------------------------------
# Full-frame steering error (same math as your original contour fit)
# ----------------------------------------------------------------------
def full_frame_error(mask, width, height):
    """
    Fits a line through the largest orange contour in the whole frame and
    returns offset_error + ANGLE_WEIGHT * slope, or None if no line is found.
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    min_area = width * height * 0.001
    valid = [c for c in contours if cv2.contourArea(c) > min_area]
    if not valid:
        return None, None

    best = max(valid, key=cv2.contourArea)

    line_mask = np.zeros_like(mask)
    cv2.drawContours(line_mask, [best], -1, 255, -1)

    # Midpoint of the tape on each row.
    points = []
    for row in range(height):
        xs = np.where(line_mask[row] > 0)[0]
        if len(xs) > 0:
            points.append(((xs[0] + xs[-1]) / 2.0, row))

    if len(points) < 2:
        return None, best

    pts = np.asarray(points, dtype=np.float64)
    slope, intercept = np.polyfit(pts[:, 1], pts[:, 0], 1)

    # Offset measured at the vertical center of the frame.
    x_ref = (height / 2.0) * slope + intercept
    offset_error = (width // 2) - x_ref

    error = offset_error + ANGLE_WEIGHT * slope
    if not np.isfinite(error):
        return None, best

    return float(error), best


# ----------------------------------------------------------------------
# Shared vision processing
# ----------------------------------------------------------------------
def analyze_frame(frame):
    """Preprocess a frame and compute the fork flag, full-frame error, and region errors."""
    frame = cv2.GaussianBlur(frame, (5, 5), 0)

    # Crop the top 15% of the image.
    height, width = frame.shape[:2]
    frame = frame[int(height * 0.15):height, :]
    height, width = frame.shape[:2]

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, LOW_ORANGE, HIGH_ORANGE)

    # Remove isolated noise, then connect nearby orange pixels.
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    # Steering error from the whole frame (this is what follow_line uses).
    full_error, best_contour = full_frame_error(mask, width, height)

    # Fork detection: a big contour spanning nearly the full width.
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_fork_area = width * height * FORK_MIN_AREA_FRAC
    wide_fork = False
    for contour in contours:
        if cv2.contourArea(contour) < min_fork_area:
            continue
        _, _, w, _ = cv2.boundingRect(contour)
        if w > width * FORK_WIDTH_FRAC:
            wide_fork = True
            break

    # Three vertical regions, each with its own line error (used for branch turning).
    third = width // 3
    regions = {
        "left":   (mask[:, :third], 0),
        "middle": (mask[:, third:third * 2], third),
        "right":  (mask[:, third * 2:], third * 2),
    }

    errors, lines = {}, {}
    for name, (region_mask, x_offset) in regions.items():
        error, line, _offset, _angle = detect_line_in_region(region_mask, x_offset, width)
        errors[name] = error
        lines[name] = (line, x_offset)

    print(
        f"FULL: {full_error} | LEFT: {errors['left']} | "
        f"MIDDLE: {errors['middle']} | RIGHT: {errors['right']}"
    )

    return {
        "frame": frame,
        "mask": mask,
        "width": width,
        "height": height,
        "third": third,
        "wide_fork": wide_fork,
        "full_error": full_error,
        "best_contour": best_contour,
        "errors": errors,
        "lines": lines,
    }


def show_debug(analysis, status=None):
    """Draw boundaries, fitted lines, errors, and show the windows. Returns True if Q pressed."""
    frame = analysis["frame"]
    height, width, third = analysis["height"], analysis["width"], analysis["third"]
    errors = analysis["errors"]

    for x in (third, third * 2):
        cv2.line(frame, (x, 0), (x, height - 1), (255, 0, 0), 2)

    colors = {"left": (255, 0, 255), "middle": (0, 255, 0), "right": (0, 255, 255)}
    labels = {"left": "L", "middle": "M", "right": "R"}

    for i, name in enumerate(("left", "middle", "right")):
        line, x_offset = analysis["lines"][name]
        draw_fitted_line(line, x_offset, colors[name], frame)

        err = errors[name]
        cv2.putText(
            frame, f"{labels[name]}: {err if err is not None else 'None'}",
            (5, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colors[name], 1
        )

    full_error = analysis["full_error"]
    cv2.putText(
        frame, f"FULL: {full_error:.1f}" if full_error is not None else "FULL: None",
        (5, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1
    )

    if analysis["best_contour"] is not None:
        cv2.drawContours(frame, [analysis["best_contour"]], -1, (0, 255, 0), 1)

    if status:
        cv2.putText(frame, status, (5, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    cv2.circle(frame, (width // 2, height // 2), 7, (255, 255, 255), -1)

    cv2.imshow("Current Line-Following Output", frame)
    cv2.imshow("Tape Mask", analysis["mask"])

    return (cv2.waitKey(1) & 0xFF) == ord("q")


# ----------------------------------------------------------------------
# Function 1: follow the line until a fork or shelf
# ----------------------------------------------------------------------
def follow_line(sock, cam, lookingForFork):
    """
    Steers on the full-frame error (offset + angle) until a fork or obstacle is detected.
    Returns (sock, result) where result is "fork", "shelf", or "quit".
    """
    cam.flush()
    fork_frames = 0
    blocked = False          # NEW: must exist before the loop

    while True:
        sock, frame = cam.read(sock)
        if frame is None:
            continue

        a = analyze_frame(frame)

        if lookingForFork:
            # Require several consecutive frames to avoid false forks.
            if a["wide_fork"]:
                fork_frames += 1
                print(f"Possible fork: {fork_frames}")
            else:
                fork_frames = 0

            if fork_frames >= FORK_CONFIRM_FRAMES:
                print("Fork detected. Stopping.")
                sock = send_command(sock, "999\n")
                show_debug(a, "FORK DETECTED - STOPPED")
                return sock, "fork"

        # Only change the flag when a message actually arrives (None = no news).
        msg = obstacle_message(sock)
        if msg == "OBSTACLE":
            blocked = True
        elif msg == "CLEAR":
            blocked = False

        if blocked:
            print("Obstacle detected. Stopping.")
            sock = send_command(sock, "999\n")
            show_debug(a, "OBSTACLE - STOPPED")
            return sock, "shelf"

        # if blocked: # USE TO WAIT INSTEAD OF STOP
        #     sock = send_command(sock, "STOP\n")
        #     show_debug(a, "OBSTACLE - WAITING")
        #     continue

        # Normal following: full-frame error.
        error = a["full_error"]
        if error is not None:
            sock = send_command(sock, f"{error:.3f}\n")
        else:
            sock = send_command(sock, "STOP\n")

        if show_debug(a):
            return sock, "quit"

# ----------------------------------------------------------------------
# Function 2: steer on a chosen region's error until it's centered
# ----------------------------------------------------------------------
def turn_to_branch(sock, amount, branch):
    if branch not in ("left", "right", "middle"):
        raise ValueError(f"branch must be 'left', 'right', or 'middle', got {branch!r}")

    #print(branch)
    if branch not in ("left", "right", "middle"):
        raise ValueError(f"branch must be 'left', 'right', or 'middle', got {branch!r}")

    # If turning left or right follow procedure otherwise go straight.
    if branch == "left":
        sock = send_command(sock, f"{0:.3f}\n")
        time.sleep(0.1)
        sock = send_command(sock, f"{-60:.3f}\n")
        time.sleep(1.5 * amount)
        sock = send_command(sock, "STOP\n")
    elif branch == "right":
        sock = send_command(sock, f"{0:.3f}\n")
        time.sleep(0.1)
        sock = send_command(sock, f"{60:.3f}\n")
        time.sleep(1.5 * amount)
        sock = send_command(sock, "STOP\n")

    return sock, "centered"

def main():   
    rclpy.init()

    node = MotionControllNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cleanup()
        finally:
            node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()

if __name__ == "__main__":
    main()
