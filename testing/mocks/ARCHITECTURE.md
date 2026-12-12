# Synthetic dependencies / mocks

The fixtures provide simulated rover motion, synthetic camera observations or adapted wheel and IMU messages. They enable isolated tests without a running world.

## Contents

[README.md](README.md) · [pathplanning](pathplanning) · [perception](perception) · [slam](slam)

## Integration limits

Some mocks publish production topic names and TF. Combining fixtures with real publishers invalidates the comparison.

## Review step

Use a separate domain for each session. Check topic publisher counts before recording.

[System architecture](../../ARCHITECTURE.md)
