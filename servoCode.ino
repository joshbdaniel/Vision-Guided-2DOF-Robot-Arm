#include <Servo.h>

Servo ShoulderServo;
Servo ElbowServo;



void setup() {
  const int ShoulderServoPin = 9;
  const int ElbowServoPin = 10;

  Serial.begin(115200);
  ShoulderServo.attach(ShoulderServoPin);
  ElbowServo.attach(ElbowServoPin);
}

void loop() {
  if (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();

    int comma = line.indexOf(',');
    if (comma > 0) {
      float shoulder = line.substring(0, comma).toFloat();
      float elbow = line.substring(comma + 1).toFloat();

      float shoulderAngle = constrain(shoulder, 0, 180);
      float elbowAngle = constrain(elbow, 0, 180);

      ShoulderServo.write(shoulderAngle);
      ElbowServo.write(elbowAngle);
    }
  }
}