# Navigation / docs

Design references explain earlier choices. Compare examples to the current implementation before reproducing a result.

The global costmap combines the occupancy map with live obstacles. The local rolling costmap follows odom. Hybrid A* supplies a path and MPPI evaluates control samples. The reviewed run used smoothed Twist. A later launch adds navigation_guard after smoothing and requires revalidation.

## Contents

[PathPlannerGuide.html](PathPlannerGuide.html) · [PathPlanningAiGuide.md](PathPlanningAiGuide.md) · [pathplanner_Documentation.html](pathplanner_Documentation.html) · [rviz_testing.html](rviz_testing.html) · [tasbeh_updates.html](tasbeh_updates.html)

## Integration limits

Earlier boundary and stale-input checks failed. A new bounded planner was visible during review. Activation alone cannot close those failures.

## Review step

Repeat narrow corridors, map edges and observation dropout with independent swept-footprint and stop-distance checks.

[System architecture](../../ARCHITECTURE.md)
