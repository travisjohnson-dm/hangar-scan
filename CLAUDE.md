# CLAUDE.md: GMR Hangar Scan Challenge

Read this at the start of every session. It's the source of truth for this project.

## What we're building

This is an entry for the GrayMatter Robotics (GMR) Hangar Scan Challenge, a 48-hour simulation hackathon.

An autonomous robot system has to find an unknown object in a large hangar, scan all of its surfaces, and output one stitched point cloud as a binary PLY in one world frame. The judges upload an object STL to our live web link and download the PLY. They also run the GitHub repo locally.

- Brief: https://gmr-hack-26.vercel.app/ (Brief, Environment, Sample Submission, Ask Questions, Upload Submissions, Results)
- Deadline: about 9:00 AM Pacific on Mon 2026-12-21. The 48-hour window started at about 9:00 AM Pacific on Sat 2026-12-19. Check the countdown banner on the site.

## Hard rules (breaking these means disqualification or a big penalty)

1. **The wall.** Only `sim/` (the truth side) may open STL files or know true robot poses. `pipeline/` (planner, mapping, localization, registration, point cloud) must NEVER read the object STL, its vertices or faces, or simulator ground-truth poses. The judges do a code review of exactly this boundary.
2. Every point in the output must come from a simulated sensor measurement. Nothing can be seeded from mesh geometry.
3. Pipeline poses must be estimated (fiducials, odometry with noise, laser tracker, SLAM). Scans are stitched with the estimated poses.
4. Fully autonomous, from STL upload to PLY output. No per-object tuning.
5. Don't touch or move the object. Every collision with the object, the hangar or another robot must be detected, shown in the viewer and written to the run log with the time and the parts involved.
6. A maximum of 20 perception sensors in total. One product counts as one sensor. Fiducials don't count.
7. Real products only, with real specs: FOV, range, resolution, noise, reach, payload, speeds, battery life, charge time. Use realistic tolerances, not best-case datasheet values.
8. The viewer shows real product models (URDF, GLB, etc.), never boxes or spheres. It also shows joint motion, drone flight, paths, sensor FOV frustums and fiducial positions. A low frame rate is fine.

Allowed: `sim/` uses the object STL to build the scene, raycast sensor data and detect collisions. `pipeline/` may know the hangar STL at `assets/hangar.stl` (it's the map; if it differs from the published file, log a warning and carry on, because the judges supply it), the hangar dimensions and the hardware specs.

## Scoring (from the brief)

- Coverage 30%: a ground-truth surface sample counts as covered when an output point is within **3 mm** of it. Points more than 100 mm from the surface are discarded. Points between 3 and 100 mm count in the RMS error but don't cover anything.
- Creative hardware 25%, time to full scan 20%, presentation 15%, output quality 10% (RMS error, alignment between platforms). Cost-effectiveness also counts.
- **OPEN QUESTION:** the Results page reports coverage at 100 mm, but the brief says 3 mm. This is being asked of the organizers. Build the scorer to report both.

## Known geometry (measured from the provided STLs)

- Hangar interior: x from -40 to 40, y from -36 to 36, floor at z=0. Roof 24 m at the eaves, 31 m at the ridge. The perimeter walkway underside is at about 5.8 m and overhangs about the outer 4 m of the floor. Stairs in the corner around x 35.7 to 37.2, y 24.5 to 34.8. A crane bridge spans y at about x≈-12, underside about 21.5 m. Roof trusses at about 19.4 to 23.4 m.
- Sample 787-10 (for development only, never hard-code): 68.3 m long (x), 60.1 m wingspan (y), 17.0 m tall, centered at the origin, tail toward -x. Fuselage top about 8 m. Belly about 2.0 m above the floor. The engine nacelles come down to about 0.9 m. Wingtips about 7.5 m. Surface area about 2,130 m².
- Sample output `scan.ply`: 297k points (binary little-endian x,y,z float32 plus a uchar sensor tag). Median error 2.8 mm, but only a 4.6 m strip along the top was covered.

**Density warning:** 3 mm coverage requires point spacing of about 4 mm or less. That's well over 100M points for a 787-sized object, or a PLY of about 1.5 GB or more. Design for this from day one: stream scans to disk in chunks, avoid holding everything in Python lists, write binary PLY, and only show a decimated preview in the browser. Don't voxel-downsample the final cloud coarser than about 2 mm. That's what killed the sample run's score: it used a 3 cm grid.

## Repo layout

```
assets/hangar.stl            # provided
assets/samples/b787_10.stl   # provided, dev only
assets/samples/scan.ply      # GMR sample output, for reference
config/sensors.yaml          # one entry per sensor: product, datasheet URL, FOV, range, resolution, noise model, rate, mount
config/platforms.yaml        # robots, drones, arms: reach, payload, joint limits, speeds, accel, battery, charge time
config/scene.yaml            # fixed mounts, fiducials, rails, pillars (everything in the BOM)
sim/                         # TRUTH SIDE: loads STLs, raycasts sensors, adds noise, moves robots, collisions, scoring
pipeline/                    # ROBOT SIDE: search, occupancy map, planner, localization, registration, merge, PLY writer
interface/                   # message types that cross the wall, plain data only
runner/                      # the only module that imports both sides; passes sensor packets and commands across
viewer/                      # web front end (three.js): upload, progress, playback with fast-forward, FOV, paths, collisions
deploy/                      # Modal app (viewer, upload API, scan jobs) and R2 storage
tests/test_wall.py           # fails if anything in pipeline/ imports sim/, trimesh-loads an STL, or reads truth poses
docs/                        # BOM PDF source, system write-up, sensor config notes
```

## Interface across the wall

- sim → pipeline: `SensorPacket{sensor_id, timestamp, frame:"sensor", points_or_depth, intensity?}` and `ProprioPacket{robot_id, timestamp, odometry_delta, joint_states, imu}`, all with noise applied by sim. Plus, depending on the hardware, `FiducialDetection` / `TrackerMeasurement`.
- pipeline → sim: `Command{robot_id, type: move_to|follow_path|joint_target|capture, params}`. Sim enforces real kinematic limits and battery, and rejects or flags collisions.
- `runner/` logs every packet and command to `runs/<id>/log.jsonl` for playback.

## Tech choices (defaults; change only with a reason)

- Python 3.11. Raycasting with Open3D `RaycastingScene` (Embree) or trimesh plus embreex. Numpy, Open3D for ICP and normals. Write PLY with a streaming binary writer.
- Viewer: three.js static site, plays back `log.jsonl` plus decimated point chunks.
- Live link: everything is served from Modal, no Vercel (decided by TJ 2026-12-20). One Modal app serves the viewer and the upload API. Each upload starts a Modal function that runs the full sim, writes the PLY and a report to Cloudflare R2, and returns signed download links. Must stay up for 120 hours after submission. Background mode (report by download link) is fine.
- Local: `make run STL=path/to/object.stl` runs the full sim and writes `runs/<id>/output.ply`, with no Modal or R2 dependency.

## Hardware

Plan v1, merged from `hardware-plan.md` on 2026-12-19. Source for specs, prices and datasheet links: `Hangar Scan: Hardware, Architecture and Bill of Materials.md` (the Perplexity report) or the vendor datasheet. Anything not confirmed stays marked `# PLACEHOLDER` with a note. Sensors and platforms stay generic classes driven by `config/sensors.yaml` and `config/platforms.yaml`; the products below fill them in at milestone 5.

### Concept

Survey-grade terrestrial laser scanners (TLS) give the accuracy. Matching each scan to the hangar model gives the pose, and a laser tracker checks it. Robots make it autonomous. Run several scanners in parallel to keep the scan time down.

### Building blocks

| Role | Product (first choice / alternative) | Notes |
|---|---|---|
| Survey scanner (TLS) | Leica RTC500 or RTC700 / Trimble X12, Z+F IMAGER 5016A | The core 3 mm sensor. Static station scans. Keep standoff ≤ about 10 m. Model range noise as a function of range and incidence angle, not the best-case figure. |
| Ground platform | Boston Dynamics Spot carrying a TLS | Covers the sides and the belly (about 2.0 m clearance), driving between stations. Engines come down to about 0.9 m, so check that the robot plus scanner fits, or scan the nacelles from beside them. Check for an official vendor integration (Trimble X-series on Spot, Leica BLK ARC on Spot). If the survey TLS can't ride on Spot, use a heavier AMR and note it. |
| Overhead platform | Existing hangar crane (bridge underside about 21.5 m) with a TLS on a hoisted, sway-damped head | Covers the fuselage crown, wing tops and horizontal tail. Reuse the sample's approach for crane positioning (bridge, trolley and hoist encoders), and add the tracker. There's only one bridge, so plan for one crane head. |
| Pose (main method) | Scan-to-hangar matching, no extra hardware (`pipeline/localize.py`) | Decided by TJ 2026-12-19. Re-check accuracy with `python -m runner.localization_check <stl>`. Every TLS scan also captures walls, roof and floor. Register those points to the published hangar STL (the map), starting from odometry. Works without line of sight to a tracker. Assumes the hangar matches its model. |
| Pose (independent check) | One Leica AT960-LR (alternative AT500) on the perimeter walkway, with plain reflectors | Each scanner carries at least 3 reflectors (position only, 80 m radius). Compare the tracker's reading with the matched pose and log the difference. Not used to compute poses. Many ground stations are hidden from it, which is fine for a check. |
| Backup reference | AprilTag panels on walls and columns | Optional coarse localization if odometry drifts too far for matching. Not sensors, so they don't count toward the 20. |
| Search | The first TLS station scans (low-density, wide) | Finds the object and seeds the occupancy map. Only add a dedicated lidar if search turns out slow. |

Drop from the Perplexity BOM: the total station, the 30–50 target tripods, handheld scanners and human-crew items. Nothing in the run can be manual.

### Sensor count (one product = one sensor; count conservatively)

Each TLS, each tracker and each Spot (it has built-in cameras) counts as one sensor. Every configuration has to stay ≤ 20.

### Configurations to sweep

Code everything so the number of scanners, robots and trackers comes from config. Run all of these on the 787 and on at least two synthetic test objects (for example, a small part and a long beam in random poses) so nothing overfits the plane:

| Config | Ground (Spot+TLS) | Crane TLS | Trackers | Sensors |
|---|---|---|---|---|
| A | 1 | 1 | 1 | 4 |
| B | 3 | 1 | 1 | 8 |
| C | 5 | 1 | 1 | 12 |

For each run, record: coverage at 3 mm and at 100 mm, RMS error, simulated time to full scan, hardware cost, sensor count and collision count. Produce one comparison table plus a chart (coverage vs time, coverage vs cost) for the write-up and presentation.

### Specs from the report to start from

- Leica RTC500/RTC700: 2M pts/s, 3D point 1.5 mm at 10 m and 3.8 mm at 50 m (1 sigma), range 1.2 mm + 10 ppm ([datasheet 06/2026](https://atgusa.com/wp-content/uploads/2026/07/Leica-RTC-specs.pdf); Leica's web page says 1.3, 3.7 and 1.0, and the config uses the larger figures), noise 0.2 mm at 10 m, angular 10", 121 x 240 x 254 mm, 5.5 kg, works upright or inverted. Reseller packages about USD 62k / 81k.
- Trimble X12: 2.187M pts/s, 2.2 mm at 20 m, 6.7 kg, "High" scan 3:07. Z+F 5016A: 2.187M pts/s, noise 0.2-0.3 mm at 10 m, 6.5 kg. Both quote required.
- Scan time per station: about 1:40 at 6 mm @ 10 m; about 3-4 min at 3 mm @ 10 m (report's estimate).
- Leica AT960-LR: 1,000 Hz, +/-15 um + 6 um/m, T-Mac rotation +/-0.01 deg typical, 14.2 kg, reseller USD 74,900. AT500: 100 Hz, same accuracy, reseller USD 41,500.
- Spot ([product page](https://bostondynamics.com/products/spot/)): payload up to 20.43 kg, 0.52-0.70 m walking height, 1.6 m/s, 564 Wh, 90 min average runtime, 60 min recharge. Leica BLK ARC on Spot is only +/-10 mm, so it can't be the 3 mm sensor.

### Hangar matching accuracy, measured 2026-12-19

Report this as the offset of object points from truth in mm, not as pose error. 120 simulated stations (787 and a tilted 30 m beam), 20 per group and object, starting 0.3 m and 2 deg off. Starting 1 m and 5 deg off gives the same numbers.

| Stations | Offset from matching alone: median / 95% / worst point |
|---|---|
| Ground, within 10 m of the object | 0.02 / 0.06 / 0.16 mm |
| Crane, within 10 m | 0.3 / 0.6 / 1.3 mm |
| Beside the long flat walls, object at any distance | 0.05 / 0.2 / 0.4 mm |

- With scanner noise, points under 10 m are 0.38 mm RMS off the surface.
- Weak directions: position along a long wall is the least supported, but the end walls, columns and trusses still hold it (at least 5.7% of the weight in every full view). It becomes unknowable if the scanner only sees about 15 m. Every such view that was over 10 mm out had at most 0.11% support, and the 3% limit rejected them all.
- Main limit: if hangar surfaces sit 5 mm (1 sigma) off the model, stations share a shift of about 6 mm and disagree by 3 to 4 mm per axis, and the fit check doesn't notice. Refinement on the object can fix the disagreement but not the shared shift.

### Registration: two layers (decided by TJ 2026-12-19)

1. **Hangar matching** (built, `pipeline/localize.py`) gives every station an absolute pose, its covariance, and the direction it is held least firmly. A fix is used only if `ok`: it fits the map and no direction is weak.
2. **Scan-to-scan refinement on the object** (built, `pipeline/refine.py`) makes overlapping stations agree with each other where it counts, on the object's surface.

Plan for layer 2:
- Object points are what layer 1 leaves over: points more than a few cm from the map. Keep a thinned set per station (about 2 cm cubes, with local normals and the sensor noise at that range and incidence).
- Pair stations that share enough object surface: same area, normals within 30 deg, matches within a gate that tightens from 30 mm to 3 mm. Point-to-plane residuals, robustly weighted, skipping edges and grazing hits.
- Solve all station poses together in one least-squares problem, not in a chain, so error can't build up from one scan to the next. Each station's hangar fix stays in as a prior, weighted by its covariance plus an allowance for the hangar not matching its model.
- The prior matters because the object alone leaves directions free: a fuselage lets scans slide along and roll around it, a flat panel lets them slide in two directions. Use the same support measure as layer 1 and let the prior hold what the overlap doesn't.
- A station with a weak hangar fix can be used if overlap holds its weak direction. Otherwise the planner rescans from elsewhere.
- Accept the refined poses only if held-out overlap residuals go down and no station moves further than its prior allows. Otherwise keep layer 1. On the published hangar layer 1 is already good to a fraction of a mm, so refinement must be shown not to make it worse.
- Test with the cases layer 1 finds hard: the hangar off its model by 5 mm, weak views, a long beam and a smooth cylinder. Report object-point offsets in mm, before and after.

Measured on the 57 stations of the full 787 run, 2026-12-19:
- Exact hangar: matching alone leaves object points 0.02 mm off (median station), 0.17 mm worst. Refinement has nothing to add, so it is rejected (it must cut the held-out residual by 20%).
- Stations made to disagree by 3 mm per axis (4 random sets): median 4.4-5.4 mm before, 0.9-1.6 mm after. Worst station 9.2-10.3 mm before, 4.3-7.7 mm after. Up to 2 of 57 stations got worse, by at most 1.5 mm.
- Not tested yet: a full mission in a hangar that is 5 mm off its model.

### First full run, 2026-12-19 (fleet A, 787, full resolution)

96.3% coverage at 3 mm, 99.1% at 100 mm, RMS 0.41 mm, 0 collisions, 3,531 s simulated scan time, 57 scan stations plus 17 search scans, 4 sensors, 261M points, 3.4 GB. About 18.5 min of computing on TJ's Mac. In a draft run the gaps were mainly the nose, engines and landing gear.

### Fleet comparison, 2026-12-19 (full resolution, `runs/sweep/`)

| Object | Fleet | Sensors | Cost (USD) | Scan time (min) | Coverage 3 mm | Coverage 100 mm | RMS (mm) | Collisions |
|---|---|---|---|---|---|---|---|---|
| Beam (30 m) | A | 4 | 303,400 | 20 | 99.7% | 100.0% | 0.48 | 0 |
| Beam (30 m) | B | 8 | 576,400 | 19 | 99.8% | 100.0% | 0.32 | 0 |
| Beam (30 m) | C | 12 | 849,400 | 17 | 99.3% | 99.7% | 0.40 | 0 |
| Small part (2.5 m) | A | 4 | 303,400 | 8 | 99.4% | 100.0% | 0.40 | 0 |
| Small part (2.5 m) | B | 8 | 576,400 | 8 | 100.0% | 100.0% | 0.31 | 0 |
| Small part (2.5 m) | C | 12 | 849,400 | 7 | 99.7% | 100.0% | 0.35 | 0 |
| 787 (68 m) | A | 4 | 303,400 | 61 | 96.3% | 99.2% | 0.43 | 0 |
| 787 (68 m) | B | 8 | 576,400 | 58 | 96.6% | 99.1% | 0.38 | 0 |
| 787 (68 m) | C | 12 | 849,400 | 59 | 97.1% | 99.2% | 0.39 | 0 |

- Prices are from the report except two placeholders in `config/platforms.yaml`: Spot (USD 74,500, its 2020 list price) and the crane's stabilised head (USD 30,000).
- The single crane scanner is the bottleneck on the 787. With 5 Spots the last ground scan ends at 25 min, then the crane works alone until 59 min. 90% of the known surface is done at 39 / 32 / 28 min for A / B / C.
- The comparison exposed two faults, now fixed: Spots walked into each other (they now keep off each other's whole path), and a beam face no scan had seen was never looked for (the planner now looks behind open edges).
- Refinement now also leaves poses alone when stations already agree within 0.6 mm. On one beam run it had moved a good station 1.8 mm off.
- **Decided by TJ 2026-12-19: fleet A is final** (1 Spot, 1 crane scanner, 1 tracker). No second overhead scanner, and the simulated crane bridge stays fixed.

### Final configuration and stress tests, 2026-12-19 (fleet A, 787, full resolution, `runs/final/`)

| Run | Scan time (min) | Coverage 3 mm | Coverage 100 mm | RMS (mm) | Collisions |
|---|---|---|---|---|---|
| Sourced specs | 61.4 | 96.7% | 99.3% | 0.42 | 0 |
| Same, with the sparse-scan planner fix (current code) | 61.3 | 95.8% | 99.1% | 0.42 | 0 |
| Crane head moving 5 times as much as assumed | 63.3 | 92.2% | 99.2% | 1.55 | 0 |
| Every flat part of the hangar 5 mm (1 sigma) off its model (current code) | 64.4 | 73.7% | 99.2% | 2.62 | 0 |

- Run the stress tests with `--crane-sway N` and `--hangar-off MM`. The robots aren't told.
- The planner fix: sparse scans gave made-up surface directions, and the crane kept going back for surface that wasn't there. Two 4 m boxes scan 23-33% faster with it (draft 12), the small part 15% and the beam 5% faster (draft 6). At full resolution on the 787 it makes no clear difference. Over seeds 0, 1 and 2, coverage was 95.8, 96.8 and 96.9% with it (mean 96.5) and 96.7, 96.2 and 96.6% without (mean 96.5). Scan time was 61.3, 66.9 and 63.0 min with it (mean 63.7) and 61.4, 63.6 and 70.7 min without (mean 65.2). Checked 2026-12-20; the fix stays. Quote the 787 as the live site's run: 96.1% at 3 mm and 99.1% within 100 mm in 61 min (decided by TJ 2026-12-20); give the 61 to 67 min, 95.8 to 96.9% spread from repeat runs alongside it.
- With a hangar off its model the scans share its error. Refinement cut the disagreement between stations from 0.9 to 0.35 mm but was rejected, because 2 stations moved further than allowed. That was before the planner fix, when the run gave 73.9%. With the current code it was rejected over 1 station.
- Wall points more than 8 mm off the model used to end up in the cloud. They now count only next to a mapped part of the object.

### Live site, 2026-12-20

- Fixes from the ChatGPT review, decided by TJ 2026-12-20 (items 1-5 and 7): the scorer keeps running totals, not every error; a scan waiting over 8 h is marked failed and the viewer retries the run list once; reports carry `check` (Verified / Degraded / Unverified from the tracker); refinement also rejects a station turned more than 4 sigma; the range offset prior is 1.2 mm; uploads are private (the list shows only `LISTED` sample runs in `deploy/web.py`, each browser remembers its own runs, and run ids end in 16 random hex digits). Item 6 (the localization retry comparison) is disclosed, not fixed.
- Live mode (added 2026-12-20): with `--live`, `runner.run` writes a playback snapshot to `runs/<id>/live/` every 30 s of computing, using hangar-matched poses (`Mission.live_reveal`). The worker uploads each one, `/runs/<id>/live/` serves it, and the viewer lists running scans and plays them as they happen; the speed control fast-forwards up to the latest moment. Background mode: a running scan is in the run list from any tab, and its PLY is downloadable there once done.

- https://travis42593--hangar-scan-web.us-east.modal.run (Modal app `hangar-scan`, R2 bucket `hangar-scan`). One web container stays warm. Limits: 15 scans a day, 110 minutes each. Redeploy with `make deploy`, but not while a scan is running.
- Small part: stored 3.5 min after upload, 99.3% at 3 mm, RMS 0.38 mm.
- Full 787: stored 49 min after upload, 96.1% at 3 mm, 99.1% at 100 mm, RMS 0.42 mm, 61 min simulated, 0 collisions, 261M points. The 3.4 GB PLY downloaded in under 3 min. Both were downloaded and scored again on TJ's Mac with the same result.

### Documents, 2026-12-20

- `docs/write-up.md`, `docs/bom.md` (PDFs made by `docs/build.py`) and `docs/sensors.md`. The BOM is generated by `docs/bom.py` (lines, ranges and totals) plus `docs/bom-tail.md` (results and a short write-up). Total USD 374,962, range 314,915 to 501,709, 15 lines, 9 of them (39.5%) without a public price. Ranges: one seller's price +/-15%, quotes and estimates a stated range per line. Coverage by aircraft region: `sim/regions.py`; closest robot clearance: `sim/clearance.py`.
- The tracker check flagged the bad stations in both stress tests: 16 of 44 with 5 times the crane motion, 41 of 44 with the hangar 5 mm off (current code), and none in normal runs.

### Open hardware checks

- Spot plus an RTC is roughly 0.77-0.95 m tall before any mount (0.52-0.70 m plus 0.25 m), so it may not fit under the 0.9 m engines.
- Spot with its scanner stands 0.93 m tall and needs about 1.05 m of clearance, so a flat underside lower than that can't be scanned. A 4 x 4 m box 1.0 m up lost its whole underside; at 1.2 m it was covered.
- Spot's payload limit covers a 5.5 kg RTC500. A vendor-supported mount for it isn't confirmed.
- **Tracker reach.** The [AT960 brochure](https://www.fullbright.com.tw/Catalog_file/HM/Leica/Leica_AT960_FB.pdf) gives T-Mac volume as a DIAMETER: 40 m for the LR, 60 m for the XR (so 20 m and 30 m radius). Plain reflectors reach 160 m diameter. From the walkway a T-Mac is out of range at most stations, which is why the tracker is only a check, with plain reflectors.
- A hoisted TLS has to hold still for a whole scan of minutes. The sway-damped head needs a real product and a residual-motion figure.
- The crane bridge is fixed geometry in the hangar STL at x about -12. The viewer moves it with the scan head. The simulation and the map still treat it as fixed, and only the hoist cable and scan head are collision-checked. TJ decided on 2026-12-19 to leave it that way.
- Scanner, tracker and scan-head models in the viewer are ours, built to published dimensions, because no openly licensed CAD was found. Spot is the real model (BSD-3).

## Milestones (in order)

1. Repo, layout, `tests/test_wall.py`, load the STLs into the scene, generic raycast sensor, binary PLY writer, scorer reporting coverage at 3 mm and 100 mm plus RMS. Uses the sample `scan.ply` to validate the scorer (expect about 0.13% at 3 mm and about 10.9% at 100 mm).
2. Generic platforms with kinematic limits, battery, collision detection and logging.
3. Pipeline: search → occupancy map → coverage planner → capture → hangar matching → object refinement → merge. End-to-end on the 787.
4. Viewer playback with real models, FOV, paths, collisions.
5. Fill in the real hardware from the BOM. Tune.
5b. Run the configuration sweep (see Hardware), pick the winner on coverage, time and cost, and show TJ the comparison before locking the BOM.
6. Deploy (Modal + R2). Local `make run` instructions in the README.
7. Docs: sensor config with datasheet links, BOM PDF with Notes justifications, write-up (architecture, scan strategy, pose estimation, registration and merging). Optional demo video.

## Review checkpoints (stop and ask TJ)

- After milestone 1: show the wall test and scorer validation.
- Before finalizing hardware (milestone 5b): show the sweep comparison, the chosen products and the total cost.
- After the first end-to-end point cloud: show coverage, RMS and a preview image.
- Before anything is pushed to a public repo, deployed, or submitted. TJ does the submitting.

## Working rules

- Never read `assets/samples/b787_10.stl` from `pipeline/`. Don't hard-code anything learned from it (sizes, positions, heights).
- Keep runtime sane. Report the simulated time to full scan from real robot speeds, not wall-clock time.
- Commit small and often, with clear messages. No secrets in the repo. Keys go in `.env`, which is gitignored.
