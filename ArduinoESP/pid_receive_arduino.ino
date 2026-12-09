int topspeed = 255;

#define FORWARD 'w'
#define LEFT 'a'
#define RIGHT 'd'
#define BACK 's'
#define STOP 'x'

const int trigPin = 12; //GOLD WIRE
const int echoPin = 13; //BROWN WIRE

int MIN_MOTOR_SPEED = 100;

// globals
bool obstacle = false;
int closeCount = 0;
int farCount = 0;
const int STOP_CM = 8;
const int CLEAR_CM = 12;   // must back off further than STOP_CM before clearing
const int CONFIRM = 3;     // consecutive readings needed to change state


void Set_Speed(int Left, int Right)
{
    Left = constrain(Left, 0, 255);
    Right = constrain(Right, 0, 255);

    if (Left > 0 && Left < MIN_MOTOR_SPEED) {
        Left = MIN_MOTOR_SPEED;
    }

    if (Right > 0 && Right < MIN_MOTOR_SPEED) {
        Right = MIN_MOTOR_SPEED;
    }

    analogWrite(5, Left);
    analogWrite(6, Right);
}

void forward () {
  //go forward
 digitalWrite(7, LOW);       //set Pin #7 to HIGH and set Pin #8 to LOW, making two left-side wheels rotate forward.
 digitalWrite(8, HIGH);
 digitalWrite(9, HIGH);        //set Pin #11 to HIGH and set Pin #9 to LOW, making two right-side wheels rotate forward.
 digitalWrite(11, LOW);
}

void back () {
   //go backward
 digitalWrite(7, HIGH);        //set Pin #7 to LOW and set Pin #8 to HIGH, making two left-side wheels rotate backward.
 digitalWrite(8, LOW);
 digitalWrite(9, LOW);       //set Pin #11 to LOW and set Pin #9 to HIGH, making two right-side wheels rotate backward.
 digitalWrite(11, HIGH);
}

void left () {
  //turn left
 digitalWrite(7, HIGH);        //set Pin #7 to LOW and set Pin #8 to HIGH, making two left-side wheels rotate backward.
 digitalWrite(8, LOW);
 digitalWrite(9, HIGH);        //set Pin #11 to HIGH and set Pin #9 to LOW, making two right-side wheels rotate forward.
 digitalWrite(11, LOW);
}

void right () {
  //turn right
 digitalWrite(7, LOW);       //set Pin #7 to HIGH and set Pin #8 to LOW, making two left-side wheels rotate forward.
 digitalWrite(8, HIGH);
 digitalWrite(9, LOW);       //set Pin #11 to LOW and set Pin #9 to HIGH, making two right-side wheels rotate backward.
 digitalWrite(11, HIGH);
}

void stopcar () {
 //stop
 analogWrite (5, 0);          //set the rotation speed of left-side wheels to "0".
 analogWrite (6, 0);          //set the rotation speed of right-side wheels to "0".
}

void setup() {
  // put your setup code here, to run once:
  pinMode (5, OUTPUT);     //Pins #5, 7, 8 are used for controlling the two left-side wheels.
  pinMode (7, OUTPUT);
  pinMode (8, OUTPUT);

  pinMode (6, OUTPUT);    //Pins #6, 9, 11 are used for controlling the two right-side wheels
  pinMode (9, OUTPUT);
  pinMode (11, OUTPUT);

  pinMode(trigPin,OUTPUT);
  pinMode(echoPin,INPUT);

  Serial.begin(115200);

  stopcar();
}

void process_direction(char direction) {
  switch(direction) {
    case FORWARD: {
      forward();
      break;      
    }

    case LEFT: {
      left();
      break;
    }
    
    case RIGHT: {
      right();
      break;
    }

    case BACK: {
      back();
      break;
    }


    case STOP: {
      stopcar();
      break;
    }
    
  }
}

void updateObstacle() {
  int cm = ultrasonicsensorcheck();
  if (cm <= 0) return;                 // ignore timeouts / no echo

  if (!obstacle) {
    if (cm <= STOP_CM) {
      if (++closeCount >= CONFIRM) {
        obstacle = true;
        closeCount = 0;
        stopcar();                     // stop immediately on the transition
        Serial.println("OBSTACLE");
      }
    } else {
      closeCount = 0;
    }
  } else {
    if (cm >= CLEAR_CM) {
      if (++farCount >= CONFIRM) {
        obstacle = false;
        farCount = 0;
        Serial.println("CLEAR");
      }
    } else {
      farCount = 0;
    }
  }
}

void loop() {
  updateObstacle();

  // put your main code here, to run repeatedly:
  while (Serial.available()) {
    String pid_command = Serial.readStringUntil('\n');
    pid_command.trim(); // remove "\n" endline character

    // if STOP received, then stop the car motors
    if (pid_command == "STOP") {
      stopcar();
      continue;
    }

    // Parse into left/right speeds and direction
    int firstCommaIndex = pid_command.indexOf(',');
    int secondCommaIndex = pid_command.indexOf(',', firstCommaIndex + 1);

    // Process both motor direction and speed
    if (firstCommaIndex > 0 && secondCommaIndex > firstCommaIndex) {
      int leftSpeed = pid_command.substring(0, firstCommaIndex).toInt();
      int rightSpeed = pid_command.substring(firstCommaIndex + 1).toInt();
      char direction = pid_command.substring(secondCommaIndex + 1)[0];

      // Process motor direction
      process_direction(direction);
      Set_Speed(leftSpeed, rightSpeed);
    }
  }
}

int ultrasonicsensorcheck() {
  // establish variables for duration of the ping, and the distance result
  // in inches and centimeters:
  long duration, inches, cm;

  // The HC-SR04 is triggered by a HIGH pulse of 10 or more microseconds.
  // Give a short LOW pulse beforehand to ensure a clean HIGH pulse:
  
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // The HC-SR04 returns a HIGH pulse
  // whose duration is the time (in microseconds) from the sending of the ping
  // to the reception of its echo off of an object.
  
  duration = pulseIn(echoPin, HIGH);

  // convert the time into a distance
  inches = microsecondsToInches(duration);
  cm = microsecondsToCentimeters(duration);

  return cm;
  // Serial.print(inches);
  // Serial.print("in, ");
  // Serial.print(cm);
  // Serial.print("cm");
  // Serial.println();

  // delay(100);
}

long microsecondsToInches(long microseconds) {
  // There are 73.746
  // microseconds per inch (i.e. sound travels at 1130 feet per second).
  // This gives the distance travelled by the ping, outbound and return,
  // so we divide by 2 to get the distance of the obstacle.
  
  return microseconds / 74 / 2;
}

long microsecondsToCentimeters(long microseconds) {
  // The speed of sound is 340 m/s or 29 microseconds per centimeter.
  // The ping travels out and back, so to find the distance of the object we
  // take half of the distance travelled.
  return microseconds / 29 / 2;
}

