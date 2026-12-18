#include "encoder_driver.h"

volatile long encoder1 = 0;
volatile long encoder2 = 0;
volatile long enc1Z    = 0;
volatile long enc2Z    = 0;

static int lastEncoded1 = 0;
static int lastEncoded2 = 0;

void updateEncoder1()
{
    int MSB = digitalRead(ENC1_A);
    int LSB = digitalRead(ENC1_B);
    int encoded = (MSB << 1) | LSB;
    int sum     = (lastEncoded1 << 2) | encoded;
    if (sum == 0b1101 || sum == 0b0100 ||
        sum == 0b0010 || sum == 0b1011) encoder1++;
    if (sum == 0b1110 || sum == 0b0111 ||
        sum == 0b0001 || sum == 0b1000) encoder1--;
    lastEncoded1 = encoded;
}

void updateEncoder2()
{
    int MSB = digitalRead(ENC2_A);
    int LSB = digitalRead(ENC2_B);
    int encoded = (MSB << 1) | LSB;
    int sum     = (lastEncoded2 << 2) | encoded;
    if (sum == 0b1101 || sum == 0b0100 ||
        sum == 0b0010 || sum == 0b1011) encoder2++;
    if (sum == 0b1110 || sum == 0b0111 ||
        sum == 0b0001 || sum == 0b1000) encoder2--;
    lastEncoded2 = encoded;
}

static void updateEnc1Z() { enc1Z++; }
static void updateEnc2Z() { enc2Z++; }

void encoderDriverInit()
{
    pinMode(ENC1_A, INPUT);
    pinMode(ENC1_B, INPUT);
    pinMode(ENC1_Z, INPUT);

    pinMode(ENC2_A, INPUT);
    pinMode(ENC2_B, INPUT);
    pinMode(ENC2_Z, INPUT);

    attachInterrupt(digitalPinToInterrupt(ENC1_A), updateEncoder1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC1_B), updateEncoder1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC1_Z), updateEnc1Z,    RISING);

    attachInterrupt(digitalPinToInterrupt(ENC2_A), updateEncoder2, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC2_B), updateEncoder2, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC2_Z), updateEnc2Z,    RISING);
}

void resetEncoders()
{
    noInterrupts();
    encoder1 = 0;
    encoder2 = 0;
    enc1Z    = 0;
    enc2Z    = 0;
    interrupts();
}