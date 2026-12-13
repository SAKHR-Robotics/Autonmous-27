# Agent Reference Guide

> This repository uses [GEMINI.md](GEMINI.md) as its primary architecture map, subsystem directory guide, and agent navigation directives.

## Documentation placement

Keep new module Markdown in `<module>/doc/`. Update the existing guide first.
For SLAM, use [SLAM/doc/README.md](SLAM/doc/README.md) as the index and
[SLAM/doc/info.md](SLAM/doc/info.md) as the current specification. Keep all
SLAM Markdown under `SLAM/doc/`, including architecture notes, task records
and validation evidence. Do not generate per-directory documentation.
See the [project rule](GEMINI.md#module-documentation).

Please refer directly to [GEMINI.md](file:///e:/SHAKR/Autonmous-27/GEMINI.md) for:
- Antigravity agent search & ignore rules (excluding `worlds/`, build artifacts, etc.)
- Subsystem package mapping (`Rover`, `SLAM`, `Perception`, `PathPlanning`, `Control`, `testing`, `docker`)
- Coordinate frames & TF tree (`map` -> `odom` -> `base_link`)
- Core topic contracts & data flow
- Primary launch and build entry points
