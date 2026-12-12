# Navigation experiments / config

Parameter files control runtime behavior. Node names must match the YAML keys. Launch overrides take precedence.

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[benchmark_config.yaml](benchmark_config.yaml) · [scenarios.yaml](scenarios.yaml)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../../ARCHITECTURE.md)
