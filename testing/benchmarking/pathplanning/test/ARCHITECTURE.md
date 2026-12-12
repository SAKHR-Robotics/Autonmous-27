# Navigation experiments / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[test_bridge_runtime.py](test_bridge_runtime.py) · [test_evaluator_contract.py](test_evaluator_contract.py) · [test_observer_contract.py](test_observer_contract.py) · [test_reports.py](test_reports.py) · [test_scenario_runner_contract.py](test_scenario_runner_contract.py) · [test_schema_v2.py](test_schema_v2.py) · [test_swept_collision.py](test_swept_collision.py)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../../ARCHITECTURE.md)
