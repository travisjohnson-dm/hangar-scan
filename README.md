# hangar-scan

Autonomous hangar scanning simulation for the GMR Hangar Scan Challenge.
[CLAUDE.md](CLAUDE.md) holds the rules, architecture and milestones.

Needs [uv](https://docs.astral.sh/uv/), which installs Python 3.11 and the rest.

    make setup
    make test
    make score STL=assets/samples/b787_10.stl PLY=assets/samples/scan.ply

`sim/` is the truth side. `pipeline/` is the robot side and never sees the object
STL or true poses; `tests/test_wall.py` enforces that. `interface/` holds the
message types that cross between them.

`config/platforms.yaml` describes the robots as joint chains with limits, batteries,
drift and collision capsules. `sim/world.py` moves them on one clock, and
`runner/session.py` passes messages across the wall and writes `log.jsonl`.

    make demo STL=assets/samples/b787_10.stl

Fleets A to C in `config/platforms.yaml` set how many Spots, cranes and trackers run.

Status: milestone 2. Hardware values still to be confirmed are marked PLACEHOLDER. The end-to-end run (`make run`)
arrives with milestone 3.
