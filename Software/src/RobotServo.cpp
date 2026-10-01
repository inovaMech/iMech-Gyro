#include <Arduino.h>
#include <RobotServo.h>

void RobotServo::begin(TwoWire& wire) {
  board = Adafruit_PWMServoDriver(0x40, wire);

  board.begin();
  board.setPWMFreq(60);  // Analog servos run at ~60 Hz updates
  delay(10);
}

void RobotServo::setLegPosition(uint8_t servo_num, uint16_t angle) {
  board.setPWM(servo_num, 0, angleToPulse(angle, LEG_SERVOMIN, LEG_SERVOMAX));
}

void RobotServo::setHeadPosition(uint16_t angle) {
  board.setPWM(HEAD_SERVO_PIN, 0, angleToPulse(angle, HEAD_SERVOMIN, HEAD_SERVOMAX));
}


uint16_t RobotServo::angleToPulse(int ang, int min, int max){
  int pulse = map(ang,0, 180, min, max);
  return pulse;
}
