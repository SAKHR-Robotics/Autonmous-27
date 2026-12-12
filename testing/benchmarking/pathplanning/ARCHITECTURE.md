# Navigation experiments / pathplanning

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[LEGACY_DESIGN.md](LEGACY_DESIGN.md) · [Path&controlTestingDoc.md](Path%26controlTestingDoc.md) · [PathPlanner_guide.pdf](PathPlanner_guide.pdf) · [README.md](README.md) · [VALIDATION.md](VALIDATION.md) · [config](config) · [global_path_benchmarking](global_path_benchmarking) · [launch](launch) · [package.xml](package.xml) · [reports](reports) · [resource](resource) · [run_testing_suite.sh](run_testing_suite.sh) · [rviz](rviz) · [scratch](scratch) · [scripts](scripts) · [setup.cfg](setup.cfg) · [setup.py](setup.py) · [test](test) · [tester_guide.html](tester_guide.html)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../ARCHITECTURE.md)
