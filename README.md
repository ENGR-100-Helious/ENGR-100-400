# ENGR 100-400 rover — Helious

The rover uses **two separate AI Thinker ESP32-CAM boards**. The navigation
ESP32 follows the line and talks to the motor Nano. The other ESP32 supplies
AprilTag video and forwards arm commands to the four-servo Nano.

| Device | Address | Firmware | Host connection |
| --- | --- | --- | --- |
| Navigation ESP32-CAM | `192.168.50.214` | `ArduinoESP/navigation_esp32/` | `/stream` on HTTP port 80; drive commands on TCP 5005 |
| AprilTag and arm ESP32-CAM | `192.168.50.213` | `ArduinoESP/tag_arm_esp32/` | `/stream` on HTTP port 80; arm angles on TCP 5006 |
| Motor Nano | USB/UART from navigation ESP32 | `ArduinoESP/navigation_nano/` | Motor commands and obstacle messages |
| Four-servo arm Nano | UART from tag/arm ESP32 | `ENGR100robotarm/ArduinoAngleControl/` | Four comma-separated angles at 115200 baud |

**Flash each ESP32 sketch to its own board.** Each sketch directory contains
its camera pin definitions and `/stream` HTTP server; open the directory's
matching `.ino` in Arduino IDE. Select **AI Thinker ESP32-CAM** for the ESP32s.
The four-servo Nano sketch needs the Arduino `Servo` library. Connect the
tag/arm ESP32's GPIO14 TX to the arm Nano's RX and share ground. GPIO13 is
configured as ESP32 RX; only connect the Nano's TX through appropriate 3.3 V
level shifting. Confirm the actual wiring before flashing or moving the arm.

## Host code

- `ros2/helious_robot/helious_robot/motion_control_node.py` is the active ROS 2 navigation node.
  It sends drive commands only to the navigation ESP32 and reads both camera
  streams over HTTP. `project_functions.py` contains socket and AprilTag helpers.
- The AprilTag IDs are `45 = middle`, `46 = left`, `47 = right`. The first
  fork-to-aisle turn remains a fixed right turn; the detected tag selects the
  subsequent shelf branch. Missing known tags cause navigation to fail while
  stopped after five seconds.
- `ros2/helious_robot/helious_robot/robot_arm_node.py` is the active ROS 2 arm node. It sends
  `shoulder,elbow,base,gripper\n` to `192.168.50.213:5006`. The ESP32 validates
  and forwards the same four values over UART to `ArduinoAngleControl.ino`.
  TCP delivery has no motion-complete acknowledgement; the node currently uses
  timed waits between positions.
- `LineFOllowing/mainTest.py`, `preThirdSplit.py`, and `robotarm/robotarmV2*`
  are experiments or calibration helpers, not the active mission entry points.
  `ENGR100robotarm/ENGR100robotarm.ino` is an older three-servo sketch and is
  not compatible with the active four-angle command protocol. The STEP files
  in `ENGR100robotarm/` are the mechanical models.

Python host dependencies include ROS 2 `rclpy` and `std_msgs`, OpenCV, NumPy,
and `pupil_apriltags`. The host must join the same network as both ESP32s.
See `ros2/README.md` for the Windows workspace setup. The `build/`, `install/`,
and `log/` directories are generated locally by colcon and are not committed.

## Repository workflow

Use `main` for reviewed, integrated code. Make each feature or hardware change
on a short-lived branch, document the corresponding flashed firmware, and
merge through a pull request after checking both communication paths. Do not
commit local virtual environments or `.DS_Store` files.
