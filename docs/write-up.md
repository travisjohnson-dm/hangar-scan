# Hangar Scan: how it works

Upload an STL of any object. Two robots find it in the hangar, scan it and return one stitched point cloud, with no human input.

| Boeing 787-10, full resolution | Result |
|---|---|
| Coverage within 3 mm | 96.1% |
| Coverage within 100 mm | 99.1% |
| Time to full scan, simulated | 61 minutes |
| RMS error | 0.42 mm |
| Closest approach to the aircraft | 0.24 m (Spot) |
| Collisions | 0 |
| Sensors | 4 of 20 |
| Hardware | $374,962, range $314,915 to $501,709 ([bill of materials](BOM.pdf)) |

*From the live site's run. Repeat runs on a Mac ranged from 95.8 to 96.9% and 61 to 67 minutes.*

Try it: **[hangar-scan-web.us-east.modal.run](https://travis42593--hangar-scan-web.us-east.modal.run)**

![Finished scan in the viewer](img/viewer-end.jpg)
*The finished 787. Blue was scanned by Spot, orange by the crane scanner. Lines are the paths they took.*

## The idea

Most large-object scans rely on targets placed around the object, or on a tracker that must see every scanner. We use **the building as the reference**. Each scan captures the walls, roof and floor as well as the object. Matching those to the known hangar model tells us where the scanner stood, to a fraction of a millimetre, with no setup and no line of sight to anything.

That leaves a small system:

- **Spot with a Leica RTC500** walks around and under the object.
- **The hangar's own crane with a second RTC500**, hung upside down, covers everything above.
- **A Leica AT960-LR tracker** on the walkway checks the scanner positions by a separate method.

Sensor details are in [sensors.md](sensors.md).

## Architecture

![The simulator and robot software are separate](img/architecture.svg)

The simulator knows the truth and the robots don't. The code keeps them apart:

- `sim/` loads the object STL, moves the robots, makes noisy measurements, detects collisions and scores the result.
- `pipeline/` is the robots' software. It gets measurements and sends commands. The only model it may open is the hangar.
- `runner/` passes messages between them, and only the plain types in `interface/`: scan points, odometry, tracker readings and command results.

`tests/test_wall.py` fails if `pipeline/` imports the simulator, opens any mesh but the hangar, or uses a name that suggests true poses. Every point in the output is a simulated measurement. None is averaged, filled in or taken from a mesh.

The simulator checks robots for collisions continuously, so thin parts can't be skipped between time steps. Each collision is logged with its time and the parts involved, and shown in the viewer.

## Scan strategy

![Scan in progress](img/viewer-mid.jpg)
*22 minutes in. Dark areas haven't been scanned yet.*

**1. Find the object.** Both robots start with a quick 30 second scan. Anything that isn't hangar is the object. The crane then takes up to three quick looks from above along the object's length.

**2. Map what is known and what is missing.** The software keeps a map of the object's surface as small patches. Each has an estimate of how much still lacks a point within 3 mm. Surfaces are closed, so where the known surface simply stops, there must be more. The map puts guessed patches there, which sends a robot round to look.

**3. Choose the next station.** For every place a robot could go, the software predicts how much missing surface it would capture, allowing for distance, angle and what blocks the view. It picks the station and scan setting that add **the most surface per second**, counting travel time. Robots take account of each other's current job, so they don't scan the same thing twice.

**4. Move safely.** Spot only walks where scans have shown the floor is clear, and stops about every 15 m to find its position again. The crane lifts over the object and lowers at the next station. Spot goes back to charge when its battery drops below 20%. On the 787 it finished with 63%.

**5. Stop.** The job ends when no station would add more than 0.25% of the known surface.

Nothing is tuned to the aircraft. The same software and settings scanned a 30 m beam and a 2.5 m part at odd angles, both to over 99%.

## Finding the scanner's position

Odometry gives a rough position, which drifts as the robot moves. Then:

1. Thin the scan to one point per 25 cm, so near surfaces don't outvote far ones.
2. Match each point to the nearest hangar surface. The limit tightens from 1.5 m to 1 cm, so object points drop out by themselves.
3. Solve for the scanner's position and direction, and for its range offset, which is constant within a scan.
4. Reject the result if too few points fit, or if any direction is poorly held. A robot that can't be located scans again and never guesses.

Over three 787 runs, this left object points 10 m from the scanner 0.03 mm from where they should be at a typical station, and 0.28 mm at the worst one. These figures assume the hangar matches its model. The section on limits covers what happens when it doesn't.

**Independent check.** The tracker measures three reflectors on each scanner mount. We compare those readings with the matched positions but never use them to change a position. Over the same three runs, the two agreed within 1.3 mm on every reading.

## Stitching the scans

**Refining on the object.** Where scans overlap on the object, a second step can adjust all the stations together so they agree. Each station is also held near its hangar position, because a smooth fuselage would otherwise let scans slide along it. A quarter of the overlap points are held back as a test. The change is kept only if those points agree clearly better and no station moves further than its hangar match allows. On a hangar that matches its model the stations typically agree within 0.3 mm already, so this step correctly leaves them alone.

**Merging.** A 787 gives about 260 million points, so the cloud never has to fit in memory:

1. Remove hangar points, points more than 13 m away and points hit at a steep slant.
2. Place each scan using its final position and range offset, and write it to disk in 1 m slices.
3. In each 2.5 mm cube, keep the one measured point with the lowest expected error.
4. Write a binary PLY in one world frame, with each point marked by which robot measured it.

![Stitched point cloud from four sides](img/cloud.png)
*The output cloud from a full 787 run.*

## Results

![Coverage, time and cost of the three fleets](img/fleets.png)

We compared 1, 3 and 5 Spots on three objects. More Spots barely help on the 787, because the single crane scanner sets the pace. We chose the smallest fleet.

| Fleet A | Coverage at 3 mm | Scan time | RMS error | Collisions |
|---|---:|---:|---:|---:|
| 787 (68 m) | 96.1% | 61 min | 0.42 mm | 0 |
| Beam (30 m) | 99.7% | 20 min | 0.48 mm | 0 |
| Small part (2.5 m) | 99.4% | 8 min | 0.40 mm | 0 |

The 787 row is the live site's run, which took 49 minutes from upload to download link. The beam and part rows are from the fleet comparison, one run each.

On the 787, 99.1% of the surface had a point within 100 mm. By part of the aircraft:

| Region | Share of surface | Within 3 mm | Within 100 mm |
|---|--:|--:|--:|
| Fuselage | 44.8% | 98.4% | 99.8% |
| Wings | 27.0% | 97.3% | 100.0% |
| Nose | 9.4% | 95.0% | 98.3% |
| Engines | 8.4% | 87.1% | 94.6% |
| Tail | 7.9% | 98.6% | 100.0% |
| Landing gear | 2.5% | 67.5% | 93.2% |

The regions are boxes measured on the sample aircraft, used only for this table (`sim/regions.py`).

**Clearance.** Replaying the true positions through the collision checker (`sim/clearance.py`), Spot came no closer than 0.24 m to the aircraft and the crane scan head no closer than 1.04 m. The scan head stayed 2.4 m from the hangar structure, and the two robots never came within 10.0 m of each other. These are gaps between the collision shapes that enclose each robot, so the real gaps are at least this large.

## Stress tests and limits

We made the simulated world worse without telling the robots, then scanned the 787 again.

| Test | Coverage at 3 mm | RMS error | Stations the tracker flagged |
|---|---:|---:|---:|
| Normal | 95.8% | 0.42 mm | 0 of 43 |
| Crane head moves 5 times as much (2.5 mm) | 92.2% | 1.55 mm | 16 of 44 |
| Hangar surfaces 5 mm off their model | 73.7% | 2.62 mm | 41 of 44 |

Each test is one run. "Off" and "moves" are 1 sigma. The crane test used a slightly earlier version of the station planner.

**The main limit is the hangar model.** If the real walls are 5 mm off the model, every scan shares that error and the cloud shifts with them. The software can't see this from the scans alone, but the tracker does. It flags a station when the two methods differ by more than 3 mm, and each run's report and the viewer say Verified, Degraded or Unverified. Normal runs come out Verified and both stress tests Degraded, although the planner's own estimate of coverage stayed near 96% in both. On a real site, we would first scan the empty hangar and use that as the model.

Other limits:

- **Low undersides.** Spot and its scanner stand 0.93 m tall and need about 1.05 m. A flat underside lower than that isn't covered.
- **The last few percent.** Most of what is missing is inside the landing gear (67.5% covered) and around the engines (87.1%), where parts hide each other from every station Spot can reach.
- **A retry shortcut.** When a scanner's first match to the hangar fails, a retry chosen on a quarter of the points replaces it without the two being compared. It only runs after a failed first match, and only fixes that pass every check are used.
- **Crane head.** How still it hangs is our assumption. No product we found publishes a figure.
- **Robots don't block scans.** The simulated scanners don't see other robots. A real system would have to remove them from the cloud.
- **Crane bridge.** The viewer moves the bridge, but the simulator treats it as fixed. Collisions are checked for the hoist cable and the scan head, not the bridge.

## Running it

```
make setup
make run STL=path/to/object.stl
make serve
```

`make run` writes `output.ply`, `report.json` and full logs to `runs/<time>/`. `make serve` opens the web app at `http://localhost:8000`. A 787 takes about 26 minutes and 6 GB of memory on a recent Mac laptop. `make test` runs all tests, including the wall test.

The viewer uses Boston Dynamics' real Spot model. The crane is cut from the hangar file. We built the scanner, tracker and scan head models to published dimensions, because no openly licensed ones were found.
