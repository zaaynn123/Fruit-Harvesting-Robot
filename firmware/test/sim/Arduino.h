/*
 * Minimal Arduino API for running the firmware on a PC against a simulated
 * arena (see sim_world.cpp). Only what the firmware uses is provided.
 */
#ifndef SIM_ARDUINO_H
#define SIM_ARDUINO_H

#include <stdint.h>
#include <stdio.h>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define F(s) (s)

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
void analogWrite(uint8_t pin, int value);
unsigned long millis();
void delay(unsigned long ms);
unsigned long pulseIn(uint8_t pin, uint8_t state, unsigned long timeout);

struct SimSerial
{
    void begin(unsigned long) {}
    void print(const char *s) { fputs(s, stdout); }
    void println(const char *s) { puts(s); }
};
extern SimSerial Serial;

#endif
