"""
HSV range tuner for orange tape.

Usage:
    python color_tuner.py <source>

<source> is a camera index (0, 1, ...), a stream URL, or a video file path.
Example:
    python color_tuner.py http://192.168.4.1:81/stream

Keys:
    p      print the current LOW/HIGH values (copy-paste ready)
    s      save the values to hsv_values.json
    SPACE  pause / resume the feed
    q      quit (prints the final values)

The processing pipeline matches follow_line: blur -> crop top 15% -> HSV ->
inRange -> open (3x3) -> close (5x5) -> largest contour.
"""

import argparse
import json
import sys
import time

import cv2
import numpy as np

# Starting values (match your current thresholds).
DEFAULT_LOW = (0, 0, 15)
DEFAULT_HIGH = (70, 255, 255)

CROP_FRAC = 0.15
MIN_AREA_FRAC = 0.001
FORK_WIDTH_FRAC = 0.95

CONTROLS = "HSV Controls"
LIVE = "Live + Contours"
MASK = "Mask"
RESULT = "Mask Applied"
SAVE_FILE = "hsv_values.json"


def nothing(_):
    pass


def make_trackbars():
    cv2.namedWindow(CONTROLS, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(CONTROLS, 420, 300)

    # OpenCV hue is 0-179; saturation and value are 0-255.
    cv2.createTrackbar("H low", CONTROLS, DEFAULT_LOW[0], 179, nothing)
    cv2.createTrackbar("H high", CONTROLS, DEFAULT_HIGH[0], 179, nothing)
    cv2.createTrackbar("S low", CONTROLS, DEFAULT_LOW[1], 255, nothing)
    cv2.createTrackbar("S high", CONTROLS, DEFAULT_HIGH[1], 255, nothing)
    cv2.createTrackbar("V low", CONTROLS, DEFAULT_LOW[2], 255, nothing)
    cv2.createTrackbar("V high", CONTROLS, DEFAULT_HIGH[2], 255, nothing)


def read_trackbars():
    low = np.array(
        [
            cv2.getTrackbarPos("H low", CONTROLS),
            cv2.getTrackbarPos("S low", CONTROLS),
            cv2.getTrackbarPos("V low", CONTROLS),
        ],
        dtype=np.uint8,
    )
    high = np.array(
        [
            cv2.getTrackbarPos("H high", CONTROLS),
            cv2.getTrackbarPos("S high", CONTROLS),
            cv2.getTrackbarPos("V high", CONTROLS),
        ],
        dtype=np.uint8,
    )
    return low, high


def format_values(low, high):
    return (
        f"low_orange = np.array({low.tolist()}, dtype=np.uint8)\n"
        f"high_orange = np.array({high.tolist()}, dtype=np.uint8)"
    )


def open_source(source):
    # A purely numeric source is a camera index.
    if source.isdigit():
        source = int(source)
    cap = cv2.VideoCapture(source)
    if cap.isOpened():
        # Keep the buffer small so the feed stays live (ignored by some backends).
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap
    cap.release()
    return None


def process(frame, low, high):
    """Run the same pipeline as follow_line and return display images."""
    frame = cv2.GaussianBlur(frame, (5, 5), 0)

    height, width = frame.shape[:2]
    frame = frame[int(height * CROP_FRAC):height, :]
    height, width = frame.shape[:2]

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, low, high)

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    min_area = width * height * MIN_AREA_FRAC
    valid = [c for c in contours if cv2.contourArea(c) > min_area]
    best = max(valid, key=cv2.contourArea) if valid else None

    overlay = frame.copy()

    # Small / rejected contours in gray, valid ones in blue, best in green.
    cv2.drawContours(overlay, contours, -1, (150, 150, 150), 1)
    cv2.drawContours(overlay, valid, -1, (255, 128, 0), 1)

    status = "Line: NOT FOUND"
    status_color = (0, 0, 255)
    fork_like = False

    if best is not None:
        cv2.drawContours(overlay, [best], -1, (0, 255, 0), 2)

        x, y, w, h = cv2.boundingRect(best)
        cv2.rectangle(overlay, (x, y), (x + w, y + h), (0, 255, 255), 1)

        fork_like = w > width * FORK_WIDTH_FRAC
        area_pct = 100.0 * cv2.contourArea(best) / (width * height)

        # Fit a line like the robot does and draw it.
        line_mask = np.zeros_like(mask)
        cv2.drawContours(line_mask, [best], -1, 255, -1)
        points = []
        for row in range(height):
            xs = np.where(line_mask[row] > 0)[0]
            if len(xs) > 0:
                points.append(((xs[0] + xs[-1]) / 2.0, row))

        if len(points) >= 2:
            pts = np.asarray(points, dtype=np.float64)
            slope, intercept = np.polyfit(pts[:, 1], pts[:, 0], 1)
            x1 = int(intercept)
            x2 = int((height - 1) * slope + intercept)
            cv2.line(overlay, (x1, 0), (x2, height - 1), (255, 0, 255), 2)

            x_ref = (height / 2.0) * slope + intercept
            offset = (width // 2) - x_ref
            cv2.putText(
                overlay, f"Offset: {offset:.1f}  Slope: {slope:.2f}", (5, 45),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
            )

        status = f"Line: FOUND  area {area_pct:.1f}%"
        status_color = (0, 255, 0)

    cv2.putText(
        overlay, status, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, status_color, 2
    )
    cv2.putText(
        overlay, f"Contours: {len(valid)} valid / {len(contours)} total", (5, 65),
        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
    )
    if fork_like:
        cv2.putText(
            overlay, "WIDE CONTOUR (fork-like)", (5, 85),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2,
        )

    # Frame center marker.
    cv2.line(overlay, (width // 2, 0), (width // 2, height - 1), (0, 255, 255), 1)

    applied = cv2.bitwise_and(frame, frame, mask=mask)
    return overlay, mask, applied


def save_values(low, high):
    with open(SAVE_FILE, "w") as f:
        json.dump({"low": low.tolist(), "high": high.tolist()}, f, indent=2)
    print(f"Saved to {SAVE_FILE}")


def main():
    parser = argparse.ArgumentParser(description="HSV range tuner")
    parser.add_argument("source", help="camera index, stream URL, or video file")
    args = parser.parse_args()

    cap = open_source(args.source)
    if cap is None:
        print(f"Could not open source: {args.source}")
        sys.exit(1)

    make_trackbars()

    paused = False
    last_frame = None
    failures = 0
    low, high = read_trackbars()

    try:
        while True:
            if not paused:
                ret, frame = cap.read()
                if not ret or frame is None:
                    failures += 1
                    print(f"Failed to read frame ({failures})")
                    if failures >= 10:
                        # Try to reconnect.
                        cap.release()
                        time.sleep(0.5)
                        cap = open_source(args.source)
                        if cap is None:
                            print("Reconnect failed.")
                            break
                        failures = 0
                    time.sleep(0.05)
                    # Fall back to the last good frame so the sliders still work.
                    if last_frame is None:
                        if cv2.waitKey(1) & 0xFF == ord("q"):
                            break
                        continue
                    frame = last_frame
                else:
                    failures = 0
                    last_frame = frame
            else:
                frame = last_frame

            low, high = read_trackbars()

            if frame is not None:
                overlay, mask, applied = process(frame, low, high)

                if np.any(low > high):
                    cv2.putText(
                        overlay, "WARNING: a low value is above its high value",
                        (5, overlay.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 0, 255), 2,
                    )

                cv2.imshow(LIVE, overlay)
                cv2.imshow(MASK, mask)
                cv2.imshow(RESULT, applied)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("p"):
                print("\n" + format_values(low, high) + "\n")
            elif key == ord("s"):
                save_values(low, high)
            elif key == ord(" "):
                paused = not paused
                print("Paused" if paused else "Resumed")
    finally:
        print("\nFinal values:")
        print(format_values(low, high))
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()