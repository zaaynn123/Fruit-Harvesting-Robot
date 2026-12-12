/*
 * Fruit-harvesting robot (Arduino Mega 2560)
 *
 * Follows the arena's black lines, counts junctions, and at each of the
 * three trees:
 *   1. turns off the line towards the tree and drives up to its stand until
 *      both front contact switches close,
 *   2. checks the fruit on each side with a TCS3200 colour sensor,
 *   3. sweeps the arm on each side whose fruit is ripe (red), pulling it into
 *      the hopper,
 *   4. backs off to the junction and rejoins the line.
 * After the last tree it reverses towards the unloading bay, tips the fruit
 * out and stops.
 *
 * Pins, speeds and timings are in config.h.
 */
#include <Arduino.h>

#include "config.h"
#include "mission.h"
#include "robot.h"

#if FRUIT_HARVESTER_DEBUG
#define LOG(msg) Serial.println(F(msg))
#else
#define LOG(msg)
#endif

namespace
{
Robot robot;

enum class State : uint8_t
{
    Running,
    Finished,
    Fault,
};

State state = State::Running;
uint8_t junctionCount = 0;
uint8_t treesVisited = 0;
uint8_t speedRight = SPEED_RIGHT;
uint8_t speedLeft = SPEED_LEFT;

// Stops for good if a manoeuvre failed, so the robot never drives blind
bool ok(bool success)
{
    if (!success)
    {
        state = State::Fault;
        robot.disable();
        LOG("FAULT: a sensor did not respond in time, robot stopped");
    }
    return success;
}

const char *ripenessName(Ripeness r)
{
    switch (r)
    {
    case Ripeness::Ripe:
        return "ripe";
    case Ripeness::Unripe:
        return "unripe";
    default:
        return "no reading";
    }
}

// At the tree stand: check both sides and pick only ripe fruit
void harvest()
{
    const Ripeness left = classify(robot.readLeftColour());
    const Ripeness right = classify(robot.readRightColour());
#if FRUIT_HARVESTER_DEBUG
    Serial.print(F("left: "));
    Serial.print(ripenessName(left));
    Serial.print(F(", right: "));
    Serial.println(ripenessName(right));
#else
    (void)ripenessName;
#endif

    const ArmPlan plan = armsFor(left, right);
    if (plan.sweepRight)
    {
        robot.sweepRightArm();
    }
    if (plan.sweepLeft)
    {
        robot.sweepLeftArm();
    }
    if (plan.sweepRight)
    {
        robot.openRightArm();
    }
    if (plan.sweepLeft)
    {
        robot.openLeftArm();
    }
}

// From a centred junction: right turn, optional straight run, second right
// turn onto the tree's spur line, then up to the stand
bool goToTree(uint16_t straightMs)
{
    if (!ok(robot.turnRight(TURN_RIGHT_BLIND_MS, TURN_RIGHT_LEFT_FWD, speedRight * 2)))
    {
        return false;
    }
    if (straightMs > 0)
    {
        robot.forward(speedRight, speedLeft);
        delay(straightMs);
        robot.stop();
    }
    return ok(robot.turnRight(TURN_RIGHT_LONG_BLIND_MS, speedLeft, speedRight * 2)) &&
           ok(robot.approachTreeStand());
}

void visitTree(JunctionAction tree)
{
    if (!ok(robot.centreOnJunction(speedRight, speedLeft)))
    {
        return;
    }

    switch (tree)
    {
    case JunctionAction::Tree1:
        LOG("tree 1");
        if (!goToTree(TREE_1_STRAIGHT_MS))
        {
            return;
        }
        harvest();
        // Back to the junction and turn round to continue the route
        ok(robot.centreOnJunctionReversing(speedRight, speedLeft)) &&
            ok(robot.turnRight(TURN_RIGHT_BLIND_MS, TURN_RIGHT_LEFT_FWD, speedRight * 2)) &&
            ok(robot.turnRight(TURN_RIGHT_BLIND_MS, TURN_RIGHT_LEFT_FWD, speedRight * 2));
        break;

    case JunctionAction::Tree2:
        LOG("tree 2");
        speedRight -= SPEED_REDUCTION_AFTER_TREE_2;
        speedLeft -= SPEED_REDUCTION_AFTER_TREE_2;
        if (!goToTree(0))
        {
            return;
        }
        harvest();
        ok(robot.centreOnJunctionReversing(speedRight, speedLeft)) &&
            ok(robot.turnRight(TURN_RIGHT_BLIND_MS, TURN_RIGHT_LEFT_FWD, speedRight * 2));
        break;

    case JunctionAction::Tree3:
        LOG("tree 3");
        if (!goToTree(TREE_3_STRAIGHT_MS))
        {
            return;
        }
        harvest();
        if (!ok(robot.centreOnJunctionReversing(speedRight, speedLeft)))
        {
            return;
        }
        // Reverse to the unloading bay and tip the fruit out
        LOG("unloading");
        robot.reverse(speedRight, speedLeft);
        delay(UNLOAD_REVERSE_MS);
        robot.stop();
        robot.dumpFruit();
        robot.disable();
        state = State::Finished;
        LOG("finished");
        break;

    default:
        break;
    }
    ++treesVisited;
}
} // namespace

void setup()
{
#if FRUIT_HARVESTER_DEBUG
    Serial.begin(SERIAL_BAUD);
#endif
    robot.begin();
    robot.armsOpen();
    delay(1500); // let the servos reach position before moving off
    LOG("start");
}

void loop()
{
    if (state != State::Running)
    {
        return; // finished or stopped after a fault: stay still
    }

    if (robot.atJunction())
    {
        ++junctionCount;
        // Keep driving briefly so the same junction is not counted twice
        delay(junctionPassMs(treesVisited));
        const JunctionAction action = actionForJunction(junctionCount);
        if (action != JunctionAction::PassThrough)
        {
            visitTree(action);
        }
        return;
    }

    robot.followLineStep(speedRight, speedLeft);
}
