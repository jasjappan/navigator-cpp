#include "motor_driver.h"

void motorDriverInit()
{
    // 25 kHz PWM – above audible range, better for most motor drivers
    analogWriteFrequency(MOTOR1_PWM, 25000);
    analogWriteFrequency(MOTOR2_PWM, 25000);

    pinMode(MOTOR1_PWM, OUTPUT);
    pinMode(MOTOR1_DIR, OUTPUT);

    pinMode(MOTOR2_PWM, OUTPUT);
    pinMode(MOTOR2_DIR, OUTPUT);

    setMotorSpeeds(0, 0);
}

void setMotor(int pwmPin, int dirPin, int speed)
{
    speed = constrain(speed, -255, 255);

    if (speed >= 0)
    {
        digitalWrite(dirPin, LOW);
        analogWrite(pwmPin, speed);
    }
    else
    {
        digitalWrite(dirPin, HIGH);
        analogWrite(pwmPin, -speed);
    }
}

void setMotorSpeeds(int motor1, int motor2)
{
    setMotor(MOTOR1_PWM, MOTOR1_DIR, motor1);
    setMotor(MOTOR2_PWM, MOTOR2_DIR, motor2);
}
