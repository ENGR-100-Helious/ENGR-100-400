#include <Servo.h>

// Serial order: shoulder servo, elbow servo, base servo, gripper servo.
// This matches robotarmV2_angles.py and the existing ArduinoPro sketch.
Servo servo_b;
Servo servo_s;
Servo servo_e;
Servo servo_g;

int current1 = 90;  // shoulder, pin 6
int current2 = 90;  // elbow, pin 9
int current3 = 85;  // base, pin 5
int current4 = 90;  // gripper, pin 10

void setup() {
  Serial.begin(115200);

  servo_b.attach(5);
  servo_s.attach(6);
  servo_e.attach(9);
  servo_g.attach(10);

  servo_b.write(current3);
  servo_s.write(current1);
  servo_e.write(current2);
  servo_g.write(current4);
}

bool parseAngles(const String &message, int &angle1, int &angle2,
                 int &angle3, int &angle4) {
  char extra;
  int fields = sscanf(message.c_str(), "%d,%d,%d,%d %c",
                      &angle1, &angle2, &angle3, &angle4, &extra);
  if (fields != 4) {
    return false;
  }

  return angle1 >= 0 && angle1 <= 180 &&
         angle2 >= 0 && angle2 <= 180 &&
         angle3 >= 0 && angle3 <= 180 &&
         angle4 >= 0 && angle4 <= 180;
}

void stepToward(int &current, int target) {
  if (current < target) {
    current++;
  } else if (current > target) {
    current--;
  }
}

void loop() {
  if (Serial.available() <= 0) {
    return;
  }

  String message = Serial.readStringUntil('\n');
  message.trim();

  int angle1, angle2, angle3, angle4;
  if (!parseAngles(message, angle1, angle2, angle3, angle4)) {
    return;
  }

  // Same gradual motion as ArduinoPro: one degree every 25 ms.
  while (current1 != angle1 || current2 != angle2 ||
         current3 != angle3 || current4 != angle4) {
    stepToward(current1, angle1);
    stepToward(current2, angle2);
    stepToward(current3, angle3);
    stepToward(current4, angle4);

    servo_s.write(current1);
    servo_e.write(current2);
    servo_b.write(current3);
    servo_g.write(current4);
    delay(25);
  }
}
