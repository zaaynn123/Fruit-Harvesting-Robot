/*
 * Runs the real firmware (fruit_harvester.ino and its modules) on a PC
 * against a simple simulated arena:
 *   - while driving forward, a junction passes under the robot every
 *     JUNCTION_SPACING_MS of driving
 *   - a spinning turn finds the line after TURN_FINDS_LINE_MS
 *   - creeping finds the junction under the side sensors after SIDE_FINDS_LINE_MS
 *   - creeping towards a tree closes contact switch 1, pivoting closes switch 2
 *   - each colour sensor reports ripe, unripe or nothing, per tree
 * Each test then checks what the robot did.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <map>
#include <vector>

#include "../fruit_harvester/fruit_harvester.ino"
#include "Arduino.h"

SimSerial Serial;

namespace sim
{
const unsigned long JUNCTION_SPACING_MS = 1500;
const unsigned long JUNCTION_WIDTH_MS = 40;
const unsigned long TURN_FINDS_LINE_MS = 300;
const unsigned long SIDE_FINDS_LINE_MS = 200;
const unsigned long SWITCH_1_CLOSES_MS = 300;
const unsigned long SWITCH_2_CLOSES_MS = 200;

enum Fruit
{
    RIPE,
    UNRIPE,
    NONE
};

struct Scenario
{
    Fruit left[3];
    Fruit right[3];
    bool standUnreachable; // contact switches never close
};

Scenario scenario;
unsigned long now = 0;
int pwm[64];
int level[64];
unsigned long modeSince = 0;
unsigned long forwardTravel = 0;
bool switch1 = false, switch2 = false;
int treesReached = 0;          // stands touched so far
std::vector<std::pair<int, int>> servoLog; // (pin, angle)
bool driveEnabled = false;
unsigned long lastMotionAt = 0;

bool spinning() { return (pwm[PIN_LEFT_FWD] && pwm[PIN_RIGHT_REV]) || (pwm[PIN_RIGHT_FWD] && pwm[PIN_LEFT_REV]); }
bool forwardOnly() { return (pwm[PIN_LEFT_FWD] || pwm[PIN_RIGHT_FWD]) && !pwm[PIN_LEFT_REV] && !pwm[PIN_RIGHT_REV]; }
bool reverseOnly() { return (pwm[PIN_LEFT_REV] || pwm[PIN_RIGHT_REV]) && !pwm[PIN_LEFT_FWD] && !pwm[PIN_RIGHT_FWD]; }
bool moving() { return driveEnabled && (pwm[PIN_LEFT_FWD] || pwm[PIN_LEFT_REV] || pwm[PIN_RIGHT_FWD] || pwm[PIN_RIGHT_REV]); }
unsigned long inMode() { return now - modeSince; }

void advance(unsigned long ms)
{
    for (unsigned long i = 0; i < ms; ++i)
    {
        ++now;
        if (forwardOnly())
        {
            ++forwardTravel;
        }
        if (moving())
        {
            lastMotionAt = now;
        }
        // Contact switches at the tree stand
        if (!scenario.standUnreachable && forwardOnly())
        {
            if (!switch1 && pwm[PIN_RIGHT_FWD] == WALL_CREEP_RIGHT && pwm[PIN_LEFT_FWD] == WALL_CREEP_LEFT &&
                inMode() >= SWITCH_1_CLOSES_MS)
            {
                switch1 = true;
            }
            if (switch1 && !switch2 && pwm[PIN_RIGHT_FWD] == 0 && pwm[PIN_LEFT_FWD] == WALL_SQUARE_SPEED &&
                inMode() >= SWITCH_2_CLOSES_MS)
            {
                switch2 = true;
                ++treesReached;
            }
        }
        if (reverseOnly())
        {
            switch1 = switch2 = false;
        }
    }
}

bool onJunction()
{
    return forwardOnly() && forwardTravel >= JUNCTION_SPACING_MS &&
           (forwardTravel % JUNCTION_SPACING_MS) < JUNCTION_WIDTH_MS;
}

int colourPeriod(Fruit fruit, int s2, int s3)
{
    if (fruit == NONE)
    {
        return 0;
    }
    const bool red = !s2 && !s3, green = s2 && s3;
    if (red)
    {
        return fruit == RIPE ? 40 : 90;
    }
    if (green)
    {
        return fruit == RIPE ? 90 : 40;
    }
    return 80; // blue
}

void reset(const Scenario &s)
{
    scenario = s;
    now = modeSince = forwardTravel = lastMotionAt = 0;
    memset(pwm, 0, sizeof pwm);
    memset(level, 0, sizeof level);
    switch1 = switch2 = false;
    treesReached = 0;
    servoLog.clear();
    driveEnabled = false;
}
} // namespace sim

/* ----------------------------------------------------- Arduino functions */

void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t value)
{
    sim::level[pin] = value;
    if (pin == PIN_HBRIDGE_ENABLE)
    {
        sim::driveEnabled = value;
    }
}

void analogWrite(uint8_t pin, int value)
{
    if (sim::pwm[pin] != value)
    {
        sim::pwm[pin] = value;
        sim::modeSince = sim::now;
    }
}

int digitalRead(uint8_t pin)
{
    using namespace sim;
    advance(1); // each read takes simulated time, so waits always progress
    const bool spin = spinning();
    switch (pin)
    {
    case PIN_LINE_MIDDLE:
        if (spin)
        {
            return inMode() >= TURN_FINDS_LINE_MS ? LOW : HIGH;
        }
        return LOW; // otherwise the robot stays centred on the line
    case PIN_LINE_LEFT:
    case PIN_LINE_FAR_LEFT:
    case PIN_LINE_RIGHT:
    case PIN_LINE_FAR_RIGHT:
        return onJunction() ? LOW : HIGH;
    case PIN_SIDE_LEFT:
    case PIN_SIDE_RIGHT:
        return ((forwardOnly() || reverseOnly()) && inMode() >= SIDE_FINDS_LINE_MS) ? HIGH : LOW;
    case PIN_WALL_SWITCH_1:
        return switch1 ? LOW : HIGH;
    case PIN_WALL_SWITCH_2:
        return switch2 ? LOW : HIGH;
    default:
        return LOW;
    }
}

unsigned long millis()
{
    return sim::now;
}

void delay(unsigned long ms)
{
    sim::advance(ms);
}

unsigned long pulseIn(uint8_t pin, uint8_t, unsigned long)
{
    using namespace sim;
    const int tree = treesReached - 1;
    assert(tree >= 0 && tree < 3 && "colour read away from a tree");
    if (pin == LEFT_COLOUR_PINS.out)
    {
        return colourPeriod(scenario.left[tree], level[LEFT_COLOUR_PINS.s2], level[LEFT_COLOUR_PINS.s3]);
    }
    return colourPeriod(scenario.right[tree], level[RIGHT_COLOUR_PINS.s2], level[RIGHT_COLOUR_PINS.s3]);
}

void simServoWrite(uint8_t pin, int angle)
{
    sim::servoLog.push_back({pin, angle});
}

/* ---------------------------------------------------------------- tests */

static int failures = 0;
#define CHECK(cond)                                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            printf("  FAIL line %d: %s\n", __LINE__, #cond);                                                           \
            ++failures;                                                                                                \
        }                                                                                                              \
    } while (0)

// Number of slow sweeps (one degree at a time) that reach `closed`
static int sweepsTo(uint8_t pin, int closed)
{
    int count = 0, previous = -1;
    for (auto &entry : sim::servoLog)
    {
        if (entry.first != pin)
        {
            continue;
        }
        if (entry.second == closed && previous >= 0 && (previous == closed - 1 || previous == closed + 1))
        {
            ++count;
        }
        previous = entry.second;
    }
    return count;
}

static void runMission(const sim::Scenario &s)
{
    sim::reset(s);
    state = State::Running;
    junctionCount = 0;
    treesVisited = 0;
    speedRight = SPEED_RIGHT;
    speedLeft = SPEED_LEFT;
    setup();
    while (state == State::Running && sim::now < 10UL * 60 * 1000)
    {
        loop();
    }
}

static void testFullMissionAllRipe()
{
    puts("full mission, all fruit ripe");
    runMission({{sim::RIPE, sim::RIPE, sim::RIPE}, {sim::RIPE, sim::RIPE, sim::RIPE}, false});
    CHECK(state == State::Finished);
    CHECK(junctionCount == 5);
    CHECK(sim::treesReached == 3);
    CHECK(sweepsTo(PIN_SERVO_LEFT_ARM, LEFT_ARM_CLOSED) == 3);
    CHECK(sweepsTo(PIN_SERVO_RIGHT_ARM, RIGHT_ARM_CLOSED) == 3);
    CHECK(!sim::driveEnabled && !sim::moving());
    printf("  mission time %.1f s\n", sim::now / 1000.0);
}

static void testOnlyRipeFruitIsPicked()
{
    puts("only ripe fruit is picked");
    // tree 1: left ripe; tree 2: none ripe; tree 3: right ripe
    runMission({{sim::RIPE, sim::UNRIPE, sim::UNRIPE}, {sim::UNRIPE, sim::UNRIPE, sim::RIPE}, false});
    CHECK(state == State::Finished);
    CHECK(sweepsTo(PIN_SERVO_LEFT_ARM, LEFT_ARM_CLOSED) == 1);
    CHECK(sweepsTo(PIN_SERVO_RIGHT_ARM, RIGHT_ARM_CLOSED) == 1);
}

static void testMissingColourReadingPicksNothing()
{
    puts("disconnected colour sensor picks nothing");
    runMission({{sim::NONE, sim::NONE, sim::NONE}, {sim::NONE, sim::NONE, sim::NONE}, false});
    CHECK(state == State::Finished);
    CHECK(sweepsTo(PIN_SERVO_LEFT_ARM, LEFT_ARM_CLOSED) == 0);
    CHECK(sweepsTo(PIN_SERVO_RIGHT_ARM, RIGHT_ARM_CLOSED) == 0);
}

static void testUnloadsOnceAndStops()
{
    puts("unloads once at the end and stays stopped");
    runMission({{sim::RIPE, sim::RIPE, sim::RIPE}, {sim::RIPE, sim::RIPE, sim::RIPE}, false});
    const unsigned long finishedAt = sim::now;
    for (int i = 0; i < 1000; ++i)
    {
        loop(); // must do nothing any more
    }
    CHECK(sim::now == finishedAt);
    CHECK(junctionCount == 5); // tree 3 is not visited again
    // The dump is one jump of both arms to closed (not a one-degree sweep)
    const auto &last = sim::servoLog;
    CHECK(last.size() >= 4);
    CHECK(last[last.size() - 4].second == RIGHT_ARM_CLOSED && last[last.size() - 3].second == LEFT_ARM_CLOSED);
}

static void testStopsWhenStandNeverReached()
{
    puts("stops safely when the tree stand is never reached");
    runMission({{sim::RIPE, sim::RIPE, sim::RIPE}, {sim::RIPE, sim::RIPE, sim::RIPE}, true});
    CHECK(state == State::Fault);
    CHECK(!sim::driveEnabled && !sim::moving());
    CHECK(sim::treesReached == 0);
    CHECK(junctionCount == 2);
    // Gave up within the timeout after starting the approach
    CHECK(sim::now < 30000);
}

static void testPureLogic()
{
    puts("mission plan and colour decision");
    CHECK(actionForJunction(1) == JunctionAction::PassThrough);
    CHECK(actionForJunction(2) == JunctionAction::Tree1);
    CHECK(actionForJunction(3) == JunctionAction::PassThrough);
    CHECK(actionForJunction(4) == JunctionAction::Tree2);
    CHECK(actionForJunction(5) == JunctionAction::Tree3);
    CHECK(actionForJunction(6) == JunctionAction::PassThrough);

    CHECK(classify({40, 90, 80}) == Ripeness::Ripe);
    CHECK(classify({90, 40, 80}) == Ripeness::Unripe);
    CHECK(classify({60, 63, 80}) == Ripeness::Unripe); // too close to call
    CHECK(classify({0, 40, 80}) == Ripeness::NoReading);
    CHECK(classify({40, 0, 80}) == Ripeness::NoReading);

    const ArmPlan plan = armsFor(Ripeness::Ripe, Ripeness::NoReading);
    CHECK(plan.sweepLeft && !plan.sweepRight);

    CHECK(junctionPassMs(0) == JUNCTION_PASS_MS_START);
    CHECK(junctionPassMs(1) == JUNCTION_PASS_MS_AFTER_TREE_1);
    CHECK(junctionPassMs(2) == JUNCTION_PASS_MS_AFTER_TREE_2);
}

int main()
{
    testPureLogic();
    testFullMissionAllRipe();
    testOnlyRipeFruitIsPicked();
    testMissingColourReadingPicksNothing();
    testUnloadsOnceAndStops();
    testStopsWhenStandNeverReached();
    if (failures)
    {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    puts("all tests passed");
    return 0;
}
