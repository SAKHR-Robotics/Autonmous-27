# Synthetic dependencies / perception

This directory groups the perception files used by synthetic dependencies.

The fixtures provide simulated rover motion, synthetic camera observations or adapted wheel and IMU messages. They enable isolated tests without a running world.

## Contents

[PerTesterDoc.md](PerTesterDoc.md) · [Readme.md](Readme.md) · [VALIDATION.md](VALIDATION.md) · [perception_test_tools](perception_test_tools)

## Integration limits

Some mocks publish production topic names and TF. Combining fixtures with real publishers invalidates the comparison.

## Review step

Use a separate domain for each session. Check topic publisher counts before recording.

[System architecture](../../../ARCHITECTURE.md)
