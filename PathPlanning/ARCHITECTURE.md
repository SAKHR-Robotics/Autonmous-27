# Navigation / PathPlanning

The global costmap combines the occupancy map with live obstacles. The local rolling costmap follows odom. Hybrid A* supplies a path and MPPI evaluates control samples. The reviewed run used smoothed Twist. A later launch adds navigation_guard after smoothing and requires revalidation.

## Contents

[Prop&Solu.md](Prop%26Solu.md) · [README.md](README.md) · [VALIDATION.md](VALIDATION.md) · [docs](docs) · [erc_path_planner](erc_path_planner) · [info.md](info.md)

## Integration limits

Earlier boundary and stale-input checks failed. A new bounded planner was visible during review. Activation alone cannot close those failures.

## Review step

Repeat narrow corridors, map edges and observation dropout with independent swept-footprint and stop-distance checks.

[System architecture](../ARCHITECTURE.md)
