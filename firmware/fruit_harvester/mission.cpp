#include "mission.h"

#include "config.h"

JunctionAction actionForJunction(uint8_t junctionCount)
{
    switch (junctionCount)
    {
    case 2:
        return JunctionAction::Tree1;
    case 4:
        return JunctionAction::Tree2;
    case 5:
        return JunctionAction::Tree3;
    default:
        return JunctionAction::PassThrough;
    }
}

ArmPlan armsFor(Ripeness left, Ripeness right)
{
    ArmPlan plan;
    plan.sweepLeft = (left == Ripeness::Ripe);
    plan.sweepRight = (right == Ripeness::Ripe);
    return plan;
}

uint16_t junctionPassMs(uint8_t treesVisited)
{
    if (treesVisited >= 2)
    {
        return JUNCTION_PASS_MS_AFTER_TREE_2;
    }
    if (treesVisited == 1)
    {
        return JUNCTION_PASS_MS_AFTER_TREE_1;
    }
    return JUNCTION_PASS_MS_START;
}
