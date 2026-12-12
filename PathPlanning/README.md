# PathPlanning

**Start with [info.md](info.md).** It is the single module handoff and operating
guide: specifications, packages, publisher/subscriber contracts, actions, clock/TF
ownership, launch arguments, required mocks, testing steps and pending work.

Production contains only real PathPlanner components. Independent testing uses
the existing `testing/mocks/pathplanning/pathplanner_mock_tools` package and runs
the real production planner with mocked dependencies.

The 12 December Jazzy build includes a map-boundary check, a locked MarsRover1
footprint and a velocity guard that holds zero on stale data. Run the
[isolated checks](info.md#f-check-the-boundary-and-stop-and-resume-behavior)
to verify the new behavior. Gazebo motion still needs a stable localization baseline.

The [validation record](VALIDATION.md) retains detailed evidence. Older `docs/`
and `Prop&Solu.md` are historical references, not the current runbook.
