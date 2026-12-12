#include "robot.h"

#include <Arduino.h>
#include <Servo.h>

namespace
{
Servo rightArm;
Servo leftArm;

bool timedOut(uint32_t start)
{
    return millis() - start > SENSOR_WAIT_TIMEOUT_MS;
}

// Moves a servo one degree at a time so the arm sweeps instead of snapping
void sweep(Servo &servo, uint8_t from, uint8_t to)
{
    const int step = (to > from) ? 1 : -1;
    for (int angle = from; angle != to + step; angle += step)
    {
        servo.write(angle);
        delay(ARM_STEP_MS);
    }
}
} // namespace

void Robot::begin()
{
    const uint8_t motorPins[] = {PIN_LEFT_FWD, PIN_LEFT_REV, PIN_RIGHT_FWD, PIN_RIGHT_REV, PIN_HBRIDGE_ENABLE};
    for (uint8_t pin : motorPins)
    {
        pinMode(pin, OUTPUT);
    }
    stop();

    const uint8_t linePins[] = {PIN_LINE_FAR_LEFT, PIN_LINE_LEFT,  PIN_LINE_MIDDLE, PIN_LINE_RIGHT,
                                PIN_LINE_FAR_RIGHT, PIN_SIDE_LEFT, PIN_SIDE_RIGHT};
    for (uint8_t pin : linePins)
    {
        pinMode(pin, INPUT);
    }

    pinMode(PIN_WALL_SWITCH_1, INPUT_PULLUP);
    pinMode(PIN_WALL_SWITCH_2, INPUT_PULLUP);
    pinMode(PIN_WALL_SWITCH_1_GND, OUTPUT);
    pinMode(PIN_WALL_SWITCH_2_GND, OUTPUT);
    digitalWrite(PIN_WALL_SWITCH_1_GND, LOW);
    digitalWrite(PIN_WALL_SWITCH_2_GND, LOW);

    leftColour_.begin();
    rightColour_.begin();

    rightArm.attach(PIN_SERVO_RIGHT_ARM);
    leftArm.attach(PIN_SERVO_LEFT_ARM);

    digitalWrite(PIN_HBRIDGE_ENABLE, HIGH);
}

/* ---------------------------------------------------------------- sensors */

LineState Robot::readLine() const
{
    LineState s;
    s.farLeft = digitalRead(PIN_LINE_FAR_LEFT) == LOW;
    s.left = digitalRead(PIN_LINE_LEFT) == LOW;
    s.middle = digitalRead(PIN_LINE_MIDDLE) == LOW;
    s.right = digitalRead(PIN_LINE_RIGHT) == LOW;
    s.farRight = digitalRead(PIN_LINE_FAR_RIGHT) == LOW;
    return s;
}

bool Robot::lineOnLeftOnly() const
{
    const LineState s = readLine();
    return !s.middle && !s.right && (s.left || s.farLeft);
}

bool Robot::lineOnRightOnly() const
{
    const LineState s = readLine();
    return !s.middle && !s.left && (s.right || s.farRight);
}

bool Robot::atJunction() const
{
    const LineState s = readLine();
    return s.middle && (s.left || s.farLeft) && (s.right || s.farRight);
}

bool Robot::wallSwitch1() const
{
    return digitalRead(PIN_WALL_SWITCH_1) == LOW;
}

bool Robot::wallSwitch2() const
{
    return digitalRead(PIN_WALL_SWITCH_2) == LOW;
}

void Robot::resetSideLatch()
{
    sideLeftSeen_ = false;
    sideRightSeen_ = false;
}

// Each side sensor is latched once it has seen the line, so the robot stops
// when the junction line has passed under both wheels, even if it is not
// perfectly square.
bool Robot::sideSensorsOnLine()
{
    sideLeftSeen_ = sideLeftSeen_ || digitalRead(PIN_SIDE_LEFT) == HIGH;
    sideRightSeen_ = sideRightSeen_ || digitalRead(PIN_SIDE_RIGHT) == HIGH;
    return sideLeftSeen_ && sideRightSeen_;
}

/* ---------------------------------------------------------------- driving */

void Robot::stop()
{
    analogWrite(PIN_LEFT_FWD, 0);
    analogWrite(PIN_LEFT_REV, 0);
    analogWrite(PIN_RIGHT_FWD, 0);
    analogWrite(PIN_RIGHT_REV, 0);
}

void Robot::disable()
{
    stop();
    digitalWrite(PIN_HBRIDGE_ENABLE, LOW);
}

// Each call first switches off the opposite input of each side, so no
// H-bridge half ever has both inputs driven.
void Robot::forward(uint8_t right, uint8_t left)
{
    analogWrite(PIN_RIGHT_REV, 0);
    analogWrite(PIN_LEFT_REV, 0);
    analogWrite(PIN_RIGHT_FWD, right);
    analogWrite(PIN_LEFT_FWD, left);
}

void Robot::reverse(uint8_t right, uint8_t left)
{
    analogWrite(PIN_RIGHT_FWD, 0);
    analogWrite(PIN_LEFT_FWD, 0);
    analogWrite(PIN_RIGHT_REV, right);
    analogWrite(PIN_LEFT_REV, left);
}

void Robot::spinLeft(uint8_t rightForward, uint8_t leftReverse)
{
    analogWrite(PIN_RIGHT_REV, 0);
    analogWrite(PIN_LEFT_FWD, 0);
    analogWrite(PIN_RIGHT_FWD, rightForward);
    analogWrite(PIN_LEFT_REV, leftReverse);
}

void Robot::spinRight(uint8_t leftForward, uint8_t rightReverse)
{
    analogWrite(PIN_RIGHT_FWD, 0);
    analogWrite(PIN_LEFT_REV, 0);
    analogWrite(PIN_LEFT_FWD, leftForward);
    analogWrite(PIN_RIGHT_REV, rightReverse);
}

void Robot::followLineStep(uint8_t right, uint8_t left)
{
    if (lineOnRightOnly())
    {
        spinRight(CORRECT_FORWARD, CORRECT_REVERSE);
    }
    else if (lineOnLeftOnly())
    {
        spinLeft(CORRECT_FORWARD, CORRECT_REVERSE);
    }
    else
    {
        forward(right, left);
    }
}

/* ------------------------------------------------------------ manoeuvres */

bool Robot::turnRight(uint16_t blindMs, uint8_t leftForward, uint8_t rightReverse)
{
    stop();
    spinRight(leftForward, rightReverse);
    delay(blindMs); // turn off the current line first

    const uint32_t start = millis();
    while (!readLine().middle)
    {
        if (timedOut(start))
        {
            stop();
            return false;
        }
    }
    stop();
    delay(SETTLE_MS);
    return true;
}

bool Robot::centreOnJunction(uint8_t right, uint8_t left)
{
    stop();
    resetSideLatch();
    const uint32_t start = millis();
    while (!sideSensorsOnLine())
    {
        if (timedOut(start))
        {
            stop();
            return false;
        }
        // Creep at the given speed until a side sensor reaches the junction,
        // then slow right down for the last few millimetres
        if (sideLeftSeen_ || sideRightSeen_)
        {
            followLineStep(CREEP_RIGHT, CREEP_LEFT);
        }
        else
        {
            followLineStep(right / 2, left);
        }
    }
    stop();
    delay(SETTLE_MS);
    return true;
}

bool Robot::centreOnJunctionReversing(uint8_t right, uint8_t left)
{
    stop();
    reverse(right / 2, left / 2);
    delay(REVERSE_FROM_TREE_MS);

    resetSideLatch();
    const uint32_t start = millis();
    while (!sideSensorsOnLine())
    {
        if (timedOut(start))
        {
            stop();
            return false;
        }
        if (lineOnLeftOnly())
        {
            spinLeft(CORRECT_FORWARD, CORRECT_REVERSE);
        }
        else if (lineOnRightOnly())
        {
            spinRight(CORRECT_FORWARD, CORRECT_REVERSE);
        }
        else
        {
            reverse(CREEP_RIGHT, CREEP_LEFT);
        }
    }
    stop();
    delay(SETTLE_MS);
    return true;
}

bool Robot::approachTreeStand()
{
    uint32_t start = millis();
    // Follow the line slowly until either contact switch closes
    while (!wallSwitch1() && !wallSwitch2())
    {
        if (timedOut(start))
        {
            stop();
            return false;
        }
        if (lineOnLeftOnly())
        {
            spinLeft(WALL_CORRECT, WALL_CORRECT);
        }
        else if (lineOnRightOnly())
        {
            spinRight(WALL_CORRECT, WALL_CORRECT);
        }
        else
        {
            forward(WALL_CREEP_RIGHT, WALL_CREEP_LEFT);
        }
    }

    // Square up: pivot on the touching side until the other switch closes
    stop();
    start = millis();
    if (wallSwitch1())
    {
        while (!wallSwitch2())
        {
            if (timedOut(start))
            {
                stop();
                return false;
            }
            forward(0, WALL_SQUARE_SPEED);
        }
    }
    else
    {
        while (!wallSwitch1())
        {
            if (timedOut(start))
            {
                stop();
                return false;
            }
            forward(WALL_SQUARE_SPEED, 0);
        }
    }
    stop();
    delay(SETTLE_MS);
    return true;
}

/* ------------------------------------------------------------------ arms */

void Robot::armsOpen()
{
    rightArm.write(RIGHT_ARM_OPEN);
    leftArm.write(LEFT_ARM_OPEN);
}

void Robot::sweepRightArm()
{
    sweep(rightArm, RIGHT_ARM_OPEN, RIGHT_ARM_CLOSED);
}

void Robot::sweepLeftArm()
{
    sweep(leftArm, LEFT_ARM_OPEN, LEFT_ARM_CLOSED);
}

void Robot::openRightArm()
{
    sweep(rightArm, RIGHT_ARM_CLOSED, RIGHT_ARM_OPEN);
}

void Robot::openLeftArm()
{
    sweep(leftArm, LEFT_ARM_CLOSED, LEFT_ARM_OPEN);
}

void Robot::dumpFruit()
{
    // Swing both arms in and back out quickly to flick the fruit out of the
    // hopper
    rightArm.write(RIGHT_ARM_CLOSED);
    leftArm.write(LEFT_ARM_CLOSED);
    delay(DUMP_HOLD_MS);
    rightArm.write(RIGHT_ARM_DUMP);
    leftArm.write(LEFT_ARM_DUMP);
    delay(DUMP_HOLD_MS);
}
