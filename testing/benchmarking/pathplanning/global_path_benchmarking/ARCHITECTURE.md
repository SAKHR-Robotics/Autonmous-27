# Navigation experiments / global_path_benchmarking

This directory groups the global path benchmarking files used by navigation experiments.

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[__init__.py](__init__.py) · [algo_node.py](algo_node.py) · [benchmarking_node.py](benchmarking_node.py) · [drop_stone.py](drop_stone.py) · [mock_perception.py](mock_perception.py) · [mock_rover_sim.py](mock_rover_sim.py) · [navigation_probe.py](navigation_probe.py) · [planner_map_probe.py](planner_map_probe.py) · [report_generator.py](report_generator.py) · [scenario_benchmark_runner.py](scenario_benchmark_runner.py) · [schema.py](schema.py) · [testing_node.py](testing_node.py)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../../ARCHITECTURE.md)
