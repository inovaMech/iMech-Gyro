#ifndef ROBOTSERVO_H
#define ROBOTSERVO_H

#include <Adafruit_PWMServoDriver.h>

#define LEG_SERVOMIN 120
#define LEG_SERVOMAX 520

#define HEAD_SERVOMIN 120
#define HEAD_SERVOMAX 550

#define HEAD_SERVO_PIN 4

class RobotServo{
    private:
        Adafruit_PWMServoDriver board;
        uint16_t angleToPulse(int ang, int min, int max);

    public:
        void begin(TwoWire& wire);
        void setLegPosition(uint8_t servo_num, uint16_t angle);
        void setHeadPosition(uint16_t angle);      
};

#endif
