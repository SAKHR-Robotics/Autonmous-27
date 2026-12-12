# Navigation experiments / scripts

Source utilities and entry points support operation outside the core algorithm.

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[__init__.py](__init__.py) · [generate_benchmark_maps.py](generate_benchmark_maps.py) · [mock_base.py](mock_base.py)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../../ARCHITECTURE.md)
