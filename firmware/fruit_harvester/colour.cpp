#include "colour.h"

#include <Arduino.h>

Ripeness classify(const ColourReading &reading)
{
    if (reading.red == 0 || reading.green == 0)
    {
        return Ripeness::NoReading;
    }
    return (reading.red + RIPE_MARGIN_US < reading.green) ? Ripeness::Ripe : Ripeness::Unripe;
}

void ColourSensor::begin()
{
    pinMode(pins_.s0, OUTPUT);
    pinMode(pins_.s1, OUTPUT);
    pinMode(pins_.s2, OUTPUT);
    pinMode(pins_.s3, OUTPUT);
    pinMode(pins_.out, INPUT);
    pinMode(pins_.gnd, OUTPUT);
    digitalWrite(pins_.gnd, LOW);

    // Output frequency scaling 20 %
    digitalWrite(pins_.s0, HIGH);
    digitalWrite(pins_.s1, LOW);
}

uint32_t ColourSensor::readChannel(bool s2, bool s3) const
{
    digitalWrite(pins_.s2, s2 ? HIGH : LOW);
    digitalWrite(pins_.s3, s3 ? HIGH : LOW);
    return pulseIn(pins_.out, LOW, COLOUR_TIMEOUT_US);
}

ColourReading ColourSensor::read() const
{
    ColourReading reading;
    reading.red = readChannel(false, false);
    reading.green = readChannel(true, true);
    reading.blue = readChannel(false, true);
    return reading;
}
