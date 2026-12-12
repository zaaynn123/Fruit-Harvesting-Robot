/*
 * Mission plan for the arena. Pure logic with no hardware access,
 * so it can be unit-tested on a PC.
 *
 * The robot counts line junctions from the start. Junctions 1 and 3 are
 * passed straight through; at junctions 2, 4 and 5 it turns off to a tree.
 */
#ifndef MISSION_H
#define MISSION_H

#include <stdint.h>

#include "colour.h"

enum class JunctionAction : uint8_t
{
    PassThrough,
    Tree1,
    Tree2,
    Tree3, // last tree: afterwards the robot unloads and stops
};

JunctionAction actionForJunction(uint8_t junctionCount);

// Which arms to sweep at a tree: only the sides where the fruit is ripe
struct ArmPlan
{
    bool sweepLeft;
    bool sweepRight;
};

ArmPlan armsFor(Ripeness left, Ripeness right);

// Time to keep driving past a counted junction, after the given number of
// trees has been visited
uint16_t junctionPassMs(uint8_t treesVisited);

#endif // MISSION_H
