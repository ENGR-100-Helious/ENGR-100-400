import cv2
import time

url = "http://192.168.50.214/stream"

cap = cv2.VideoCapture(url)

print("Camera opened:", cap.isOpened())

while True:
    start = time.time()

    ret, frame = cap.read()

    elapsed = time.time() - start

    if not ret:
        print("Frame failed!")
        continue

    print(f"Frame received: {elapsed:.3f}s")

    cv2.imshow("ESP32 Camera", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()