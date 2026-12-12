#ifndef SIM_SERVO_H
#define SIM_SERVO_H

#include <stdint.h>

void simServoWrite(uint8_t pin, int angle);

class Servo
{
  public:
    void attach(int pin) { pin_ = static_cast<uint8_t>(pin); }
    void write(int angle) { simServoWrite(pin_, angle); }

  private:
    uint8_t pin_ = 0;
};

#endif
