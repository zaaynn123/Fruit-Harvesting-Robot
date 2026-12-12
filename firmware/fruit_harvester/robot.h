/*
 * Hardware layer: drive motors, line sensors, contact switches and arms.
 *
 * Every function that waits for a sensor gives up after
 * SENSOR_WAIT_TIMEOUT_MS and returns false; the mission then stops the robot
 * instead of driving on blindly.
 */
#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

#include "colour.h"

struct LineState
{
    bool farLeft, left, middle, right, farRight; // true = over the black line
};

class Robot
{
  public:
    void begin();

    /* Sensors */
    LineState readLine() const;
    bool lineOnLeftOnly() const;  // drifted right: line under left sensors only
    bool lineOnRightOnly() const; // drifted left: line under right sensors only
    bool atJunction() const;      // line across the whole front array
    bool wallSwitch1() const;
    bool wallSwitch2() const;

    /* Driving (PWM 0-255 per side) */
    void stop();
    void forward(uint8_t right, uint8_t left);
    void reverse(uint8_t right, uint8_t left);
    void spinLeft(uint8_t rightForward, uint8_t leftReverse);
    void spinRight(uint8_t leftForward, uint8_t rightReverse);
    void disable(); // stop and switch the H-bridge off

    /* One step of line following: correct towards the line or drive straight.
     * Does not handle junctions. */
    void followLineStep(uint8_t right, uint8_t left);

    /* Manoeuvres; false = a sensor did not respond in time */
    bool turnRight(uint16_t blindMs, uint8_t leftForward, uint8_t rightReverse);
    bool centreOnJunction(uint8_t right, uint8_t left);
    bool centreOnJunctionReversing(uint8_t right, uint8_t left);
    bool approachTreeStand();

    /* Arms */
    void armsOpen();
    void sweepRightArm();
    void sweepLeftArm();
    void openRightArm();
    void openLeftArm();
    void dumpFruit();

    /* Colour sensors */
    ColourReading readLeftColour() const { return leftColour_.read(); }
    ColourReading readRightColour() const { return rightColour_.read(); }

  private:
    void resetSideLatch();
    bool sideSensorsOnLine(); // both side sensors have seen the line

    ColourSensor leftColour_{LEFT_COLOUR_PINS};
    ColourSensor rightColour_{RIGHT_COLOUR_PINS};
    bool sideLeftSeen_ = false;
    bool sideRightSeen_ = false;
};

#endif // ROBOT_H
