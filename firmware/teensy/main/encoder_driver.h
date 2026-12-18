#pragma once
#include <Arduino.h>

#define ENC1_A  10
#define ENC1_B  11
#define ENC1_Z  12

#define ENC2_A  33
#define ENC2_B  36
#define ENC2_Z  37

#define CPR              2500
#define COUNTS_PER_REV   (CPR * 4)

extern volatile long encoder1;
extern volatile long encoder2;
extern volatile long enc1Z;
extern volatile long enc2Z;

void encoderDriverInit();
void resetEncoders();
void updateEncoder1();
void updateEncoder2();