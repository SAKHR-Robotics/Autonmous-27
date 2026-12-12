# Navigation experiments / scratch

This directory groups the scratch files used by navigation experiments.

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[generate_explanation_pdf.py](generate_explanation_pdf.py) · [generate_pdf.py](generate_pdf.py) · [test_astar.py](test_astar.py)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../../ARCHITECTURE.md)
