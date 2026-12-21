# hangar-scan

Autonomous hangar scanning simulation for the GMR Hangar Scan Challenge.

**Live: https://travis42593--hangar-scan-web.us-east.modal.run**

- [How it works](docs/write-up.md) ([PDF](docs/write-up.pdf)): architecture, scan strategy, positioning, stitching, results and limits
- [Bill of materials](docs/BOM.pdf)
- [Sensor configuration](docs/sensors.md), with datasheet links
- [CLAUDE.md](CLAUDE.md): working notes, with every measurement and decision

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

Full autonomous run, from STL to `output.ply`, `report.json` and logs in `runs/<time>/`:

    make run STL=assets/samples/part.stl                # quick check: a 2.5 m pipe elbow, about 2 minutes
    make run STL=path/to/object.stl
    make run STL=path/to/object.stl ARGS="--draft 6"    # coarse check of the whole mission
    uv run python -m runner.preview runs/<id>/output.ply

Web app: upload an STL, follow the run, play it back in 3D and download the PLY. It lists
every finished run in `runs/`.

    make serve                                          # http://localhost:8000

The same app can be hosted online: see [deploy/README.md](deploy/README.md).

Fleet comparison on an aircraft, a beam and a small part, then its table and charts:

    make sweep STL=assets/samples/b787_10.stl
    uv run python -m runner.compare

How it works (`pipeline/mission.py`): search scans find the object, each scan is located
by matching it to the hangar model, stations are chosen by how much unscanned surface they
add per second, then overlapping scans are refined on the object and merged on disk.

The viewer (`viewer/`) is plain three.js, with no build step. Spot is the real robot's model
(MuJoCo Menagerie, BSD-3) and the crane is cut from the hangar file. The Leica scanner and
tracker have no openly licensed CAD, so `viewer/build_models.py` models them to published
dimensions. The viewer moves the hangar's crane bridge, while the simulation keeps it as a fixed
obstacle and collision-checks only the hoist cable and scan head.

Hardware values that are assumptions are marked PLACEHOLDER in `config/`.
