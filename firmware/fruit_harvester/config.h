/*
 * Robot configuration: pins, speeds, timings and thresholds.
 *
 * The two drive sides need very different PWM values to run straight; change
 * them together and re-test on the arena.
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ------------------------------------------------------------------ pins */

// H-bridge: one PWM input per direction per side, plus a shared enable
const uint8_t PIN_LEFT_FWD = 2;
const uint8_t PIN_LEFT_REV = 3;
const uint8_t PIN_RIGHT_FWD = 5;
const uint8_t PIN_RIGHT_REV = 6;
const uint8_t PIN_HBRIDGE_ENABLE = 47;

// Front line-sensor array, left to right. Reads LOW over the black line.
const uint8_t PIN_LINE_FAR_LEFT = 25;
const uint8_t PIN_LINE_LEFT = 37;
const uint8_t PIN_LINE_MIDDLE = 31;
const uint8_t PIN_LINE_RIGHT = 33;
const uint8_t PIN_LINE_FAR_RIGHT = 27;

// Side sensors level with the wheels, used to stop centred on a junction.
// Read HIGH over the black line.
const uint8_t PIN_SIDE_LEFT = 35;
const uint8_t PIN_SIDE_RIGHT = 39;

// Front contact switches, closed when the robot is square against the tree
// stand. Each switch is grounded through its own output pin.
const uint8_t PIN_WALL_SWITCH_1 = 51;
const uint8_t PIN_WALL_SWITCH_1_GND = 50;
const uint8_t PIN_WALL_SWITCH_2 = 53;
const uint8_t PIN_WALL_SWITCH_2_GND = 52;

// TCS3200 colour sensors, one facing each side of the tree
struct ColourSensorPins
{
    uint8_t s0, s1, s2, s3, out, gnd;
};
const ColourSensorPins LEFT_COLOUR_PINS = {26, 24, 23, 20, 12, 22};
const ColourSensorPins RIGHT_COLOUR_PINS = {44, 45, 40, 43, 13, 42};

// Arm servos (must not share pins with the motors)
const uint8_t PIN_SERVO_RIGHT_ARM = 9;
const uint8_t PIN_SERVO_LEFT_ARM = 10;

/* ---------------------------------------------------------------- speeds */

// Straight driving (PWM 0-255)
const uint8_t SPEED_RIGHT = 45;
const uint8_t SPEED_LEFT = 200;
// Both sides are slowed by this much after the second tree
const uint8_t SPEED_REDUCTION_AFTER_TREE_2 = 10;

// Line correction: one side forward, the other backwards
const uint8_t CORRECT_FORWARD = 110;
const uint8_t CORRECT_REVERSE = 80;
// Gentler correction used while pressing against the tree stand
const uint8_t WALL_CORRECT = 60;

// Creeping forward / backward while centring on a junction
const uint8_t CREEP_RIGHT = 27;
const uint8_t CREEP_LEFT = 20;
const uint8_t WALL_CREEP_RIGHT = 35;
const uint8_t WALL_CREEP_LEFT = 28;
// Pivoting one side to square up against the stand
const uint8_t WALL_SQUARE_SPEED = 100;

// 90-degree right turn: left forward, right backwards
const uint8_t TURN_RIGHT_LEFT_FWD = 250;

/* --------------------------------------------------------------- timings */

const uint16_t TURN_RIGHT_BLIND_MS = 500;       // turn before looking for the line
const uint16_t TURN_RIGHT_LONG_BLIND_MS = 1000; // longer turn used before a tree
const uint16_t SETTLE_MS = 1000;                // pause after each manoeuvre
const uint16_t REVERSE_FROM_TREE_MS = 500;      // back off before re-centring

// Drive past a counted junction so it is not counted twice; increases as
// the robot gets faster on the later legs
const uint16_t JUNCTION_PASS_MS_START = 0;
const uint16_t JUNCTION_PASS_MS_AFTER_TREE_1 = 50;
const uint16_t JUNCTION_PASS_MS_AFTER_TREE_2 = 150;

// Straight run between the two right turns before each tree
const uint16_t TREE_1_STRAIGHT_MS = 800;
const uint16_t TREE_3_STRAIGHT_MS = 1100;
// Reverse run from tree 3 towards the unloading bay
const uint16_t UNLOAD_REVERSE_MS = 1800;

// Safety: any wait for a sensor gives up after this long and stops the robot
const uint16_t SENSOR_WAIT_TIMEOUT_MS = 5000;

/* ----------------------------------------------------------------- arms */

// Angles for each arm: "open" = swung out, ready; "closed" = swept in over
// the hopper, which pulls the fruit off the branch
const uint8_t RIGHT_ARM_OPEN = 0;
const uint8_t RIGHT_ARM_CLOSED = 115;
const uint8_t LEFT_ARM_OPEN = 180;
const uint8_t LEFT_ARM_CLOSED = 70;
const uint8_t ARM_STEP_MS = 50; // per degree: a slow sweep keeps the fruit in

// Unloading: both arms swing past "open" to tip the fruit out over the bay
const uint8_t RIGHT_ARM_DUMP = 0;
const uint8_t LEFT_ARM_DUMP = 180;
const uint16_t DUMP_HOLD_MS = 1500;

/* ------------------------------------------------------- colour sensing */

// A fruit is ripe (red) when the red channel is clearly stronger than green.
// The TCS3200 outputs a period: a shorter period means a stronger colour.
// The margin rejects readings where red and green are almost equal.
const uint16_t RIPE_MARGIN_US = 5;
// pulseIn() timeout per channel; 0 counts as "no reading"
const uint32_t COLOUR_TIMEOUT_US = 50000;

/* ----------------------------------------------------------------- misc */

const uint32_t SERIAL_BAUD = 115200;
// Set to 1 to print state changes on the serial monitor
#define FRUIT_HARVESTER_DEBUG 0

#endif // CONFIG_H
