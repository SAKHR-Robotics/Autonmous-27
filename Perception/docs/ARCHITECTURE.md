# Perception pipelines / docs

Design references explain earlier choices. Compare examples to the current implementation before reproducing a result.

Terrain and marker processing share camera time and TF. Terrain supplies obstacle boxes. Marker observations become tracked poses, usable targets and optionally native RTAB-Map landmarks. The planner consumes obstacle geometry independently of marker recognition.

## Contents

[Perception guide.pdf](Perception%20guide.pdf) · [PerceptionAiGuide.md](PerceptionAiGuide.md) · [perception.html](perception.html) · [ros dataset](ros%20dataset)

## Integration limits

A displayed box cannot establish ground accuracy. A detected ID alone cannot establish a reliable navigation target.

## Review step

Compare synthetic ground truth with terrain markers and inspect target quality flags against the raw image.

[System architecture](../../ARCHITECTURE.md)
