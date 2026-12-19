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

Allowed: `sim/` uses the object STL to build the scene, raycast sensor data and detect collisions. `pipeline/` may know the published hangar STL (it's the map), the hangar dimensions and the hardware specs.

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
runner/                      # the only module that imports both sides; passes sensor packets and commands across
viewer/                      # web front end (three.js): upload, progress, playback with fast-forward, FOV, paths, collisions
deploy/                      # Modal job, R2 upload, Vercel config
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
- Live link: static front end on Vercel. Upload goes to a Modal function (GPU optional) that runs the full sim, writes the PLY and a report to Cloudflare R2, and returns signed download links. Must stay up for 120 hours after submission. Background mode (report by download link) is fine.
- Local: `make run STL=path/to/object.stl` runs the full sim and writes `runs/<id>/output.ply`, with no Modal or R2 dependency.

## Hardware

**TBD: waiting on the BOM research.** Until then, implement sensors as generic parameterized classes (area structured-light camera, line profiler, spinning lidar, terrestrial laser scanner, tracker) driven by `config/sensors.yaml`, with placeholder values clearly marked `# PLACEHOLDER`. Platforms the same way (crane hoist, drone, ground robot, arm on rail).

Working concept, to be confirmed:
- Fast global search with fixed or crane lidar, to find the object and build a coarse occupancy map.
- A crane-carried high-rate scan head for top surfaces.
- Mobile close-range scanning (drones and/or low ground robot) for sides and undersides. Remember the 0.9 m clearance under the engines.
- Precise pose estimation (fiducials and/or laser tracker) so registration error stays well under 3 mm.
- Skip deep cavities (engine intakes, gear bays) unless time allows.

## Milestones (in order)

1. Repo, layout, `tests/test_wall.py`, load the STLs into the scene, generic raycast sensor, binary PLY writer, scorer reporting coverage at 3 mm and 100 mm plus RMS. Uses the sample `scan.ply` to validate the scorer (expect about 0.13% at 3 mm and about 10.9% at 100 mm).
2. Generic platforms with kinematic limits, battery, collision detection and logging.
3. Pipeline: search → occupancy map → coverage planner → capture → pose estimation → registration → merge. End-to-end on the 787.
4. Viewer playback with real models, FOV, paths, collisions.
5. Fill in the real hardware from the BOM. Tune.
6. Deploy (Vercel + Modal + R2). Local `make run` instructions in the README.
7. Docs: sensor config with datasheet links, BOM PDF with Notes justifications, write-up (architecture, scan strategy, pose estimation, registration and merging). Optional demo video.

## Review checkpoints (stop and ask TJ)

- After milestone 1: show the wall test and scorer validation.
- Before finalizing hardware: show the chosen products and the total cost.
- After the first end-to-end point cloud: show coverage, RMS and a preview image.
- Before anything is pushed to a public repo, deployed, or submitted. TJ does the submitting.

## Working rules

- Never read `assets/samples/b787_10.stl` from `pipeline/`. Don't hard-code anything learned from it (sizes, positions, heights).
- Keep runtime sane. Report the simulated time to full scan from real robot speeds, not wall-clock time.
- Commit small and often, with clear messages. No secrets in the repo. Keys go in `.env`, which is gitignored.
