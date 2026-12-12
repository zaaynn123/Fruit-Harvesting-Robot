/*
 * TCS3200 colour sensor and the ripeness decision.
 */
#ifndef COLOUR_H
#define COLOUR_H

#include <stdint.h>

#include "config.h"

struct ColourReading
{
    uint32_t red;   // output period in microseconds per channel;
    uint32_t green; // shorter = more of that colour
    uint32_t blue;
};

enum class Ripeness : uint8_t
{
    Ripe,
    Unripe,
    NoReading, // sensor timed out or disconnected
};

// Pure decision, separate from the hardware so it can be unit-tested.
Ripeness classify(const ColourReading &reading);

class ColourSensor
{
  public:
    explicit ColourSensor(const ColourSensorPins &pins) : pins_(pins) {}

    void begin();
    ColourReading read() const; // takes a fresh reading every call

  private:
    uint32_t readChannel(bool s2, bool s3) const;

    ColourSensorPins pins_;
};

#endif // COLOUR_H
